function ggv = build_ggv(veh, V_grid, build_surface)
%BUILD_GGV Construct the G-G-V envelope: for every speed in V_grid, the
% steady-state lateral limit (ay_max), the traction/engine-limited forward
% acceleration (ax_accel_max) and the braking deceleration (ax_brake_max),
% balancing tire grip against aero downforce, 4-corner load transfer,
% yaw-moment equilibrium, drag/rolling resistance, rotating inertia and
% engine + driveline thrust.
%
%   ggv = build_ggv(veh, V_grid)
%   ggv = build_ggv(veh, V_grid, build_surface)
%   V_grid : row vector of speeds [m/s], e.g. 0:0.25:45
%   build_surface : OPTIONAL, default TRUE. When true, also builds the
%       simultaneous (V, ay) envelope surface (sim/build_ggv_surface.m) and
%       attaches it as ggv.surface -- what accel_ax_limit.m and
%       backward_integration.m consume (via ggv_surface_lookup.m). Pass
%       FALSE to skip it; those two then fall back to the friction-ellipse
%       combination of the pure-axis limits below. Since 2026-09-24 the
%       surface uses the same vectorized kernel as this file and costs
%       about as much as the 1-D envelope, so the opt-out is kept only for
%       backward compatibility of callers (sensitivity_sweep.m,
%       demo_LLTD_sweep.m).
%
%   ggv.V, ggv.ay_max, ggv.ax_accel_max, ggv.ax_brake_max  [m/s^2, signed
%       so that ax_accel_max > 0 and ax_brake_max < 0]
%   ggv.Fz_front, ggv.Fz_rear (static+aero, ax=0) for reference/plots
%   ggv.front_grip_share(V)   : front axle's share of the total lateral
%       CAPACITY at ay_max (every tire at its own peak; the driven axle's
%       capacity already reduced by the thrust needed to hold speed)
%   ggv.front_weight_share(V) : the share of lateral force the front MUST
%       carry in steady cornering -- fixed by yaw-moment equilibrium at
%       b/L = veh.weight_dist_front
%   ggv.balance_indicator(V)  = front_weight_share - front_grip_share.
%       >0 -> the front has less capacity than it must carry relative to
%       the rear -> the FRONT axle saturates first -> limit UNDERSTEER.
%       <0 -> the REAR saturates first -> limit OVERSTEER.
%       (SIGN FIX 2026-09-24, solver code review finding L1: this used to
%       be grip_share - weight_share and was still labelled ">0 =
%       understeer", which is backwards -- every LLTD_front from 0.30 to
%       0.55 was rear-limited while the old number read positive. Balance
%       values recorded before 2026-09-24 flip sign.)
%   ggv.front_limited(V) : true where the front axle limits ay_max
%       (equivalent to balance_indicator > 0)
%   ggv.LLTD_total_front : front share of the TOTAL lateral load transfer
%       (geometric + elastic); veh.LLTD_front is the elastic share only
%   ggv.brake_binding_front(V), ggv.brake_bias_utilization(V),
%   ggv.brake_hw_limited_front/_rear(V), ggv.brake_hw_axle_force_N
%       ([front rear], N) : braking diagnostics, see solve_ax_limits.m
%   ggv.brake_lock_margin : [front rear] brake-hardware force at max pedal
%       effort over the axle's tyre capacity, minus 1, at the V = 0 maximum
%       braking state -- rule T.3.1.2.c requires the system to be "capable
%       of locking all four wheels" (brake test IN.14.2), so both must be >= 0
%       (warned once per session if not)
%
% Physics: sim/solve_ay_limit.m (lateral, yaw-balanced) and
% sim/solve_ax_limits.m (longitudinal at a given ay, here ay = 0) -- both
% documented in full in their headers and in
% docs/THEORY_AND_DESIGN_GUIDE.md. REWRITTEN 2026-09-24 (findings L2, L4,
% L14): the per-speed fixed-point loops that used to live here summed all
% four tire peaks for ay_max (no yaw balance, 2.5-8% optimistic) and, for
% braking, oscillated without converging whenever the rear axle limited
% (answer depended on iteration parity). Both are now solved by bisection
% in the shared kernels, so this file and build_ggv_surface.m give
% identical results at ay = 0 by construction.

if nargin < 3 || isempty(build_surface), build_surface = true; end

if ~any(strcmpi(veh.drive_layout, {'RWD', 'FWD', 'AWD'}))
    error('build_ggv:badDriveLayout', ...
        'veh.drive_layout must be ''RWD'', ''FWD'', or ''AWD'' (got ''%s'').', veh.drive_layout);
end

V = V_grid(:)';
ggv.V = V;
ggv.tire_ellipse_exp = veh.tire.ellipse_exp;   % used by combined_ax_limit.m callers

% ---- Lateral limit (yaw-balanced) ----
[ggv.ay_max, dl] = solve_ay_limit(veh, V);

% ---- Pure longitudinal limits (ay = 0) ----
[ax_acc, ax_brk, db] = solve_ax_limits(veh, V, zeros(size(V)));
ggv.ax_accel_max = ax_acc;
ggv.ax_brake_max = -ax_brk;

% ---- Reference axle loads (static + aero, ax = 0) ----
[Fdown, ~, hRide, cop] = aero_converged(veh, V, 0);      % ride-height-converged (14 Oct 2026)
ggv.Fz_front = veh.Fz_front_static + Fdown .* cop;
ggv.Fz_rear  = veh.Fz_rear_static  + Fdown .* (1 - cop);
ggv.Fdown = Fdown; ggv.CoP_front = cop; ggv.rideHeight_mm = hRide;   % for the aero balance chart

% ---- Handling balance ----
ggv.front_grip_share   = dl.Fy_front_cap ./ max(dl.Fy_front_cap + dl.Fy_rear_cap, eps);
ggv.front_weight_share = veh.weight_dist_front * ones(size(V));
ggv.balance_indicator  = ggv.front_weight_share - ggv.front_grip_share;   % >0 = understeer (front saturates first)
ggv.front_limited      = dl.front_limited;
% total front share of the lateral load transfer (geometric + elastic),
% from a unit-ay load case without wheel lift -- compare with
% veh.LLTD_front, which is the ELASTIC (roll-stiffness) share only
[FL1, FR1, RL1, RR1] = four_corner_loads(veh, 0, 1, 0);
ggv.LLTD_total_front = (FR1 - FL1) / max((FR1 - FL1) + (RR1 - RL1), eps);

% ---- Braking diagnostics ----
ggv.brake_binding_front    = db.brake_front_binding;
ggv.brake_bias_utilization = db.brake_utilization;
ggv.brake_hw_limited_front = db.brake_hw_limited_front;
ggv.brake_hw_limited_rear  = db.brake_hw_limited_rear;
ggv.brake_hw_axle_force_N  = db.brake_hw_axle_force_N;
[~, b0] = solve_ax_limits(veh, 0, 0);                   % V = 0 braking limit (brake test speed)
ggv.brake_lock_margin      = brakeLockMargin(veh, ggv.brake_hw_axle_force_N, b0);

% ---- Tire-model validity note (placeholder data, not an error) ----
warnTireLoadRange(veh, dl);

% ---- Lateral-limit calibration to the yaw-moment diagram (3 Nov 2026, lapsim/ayCalibration.m) ----
% The pure lateral limit above lets every tyre sit at its own peak at once; the yaw-moment diagram (yawMomentDiagram, the
% 4-wheel model with slip angles, toe / Ackermann / roll steer and camber) cannot. car.sim.ayScale = k (scalar, or struct
% V / k) scales ay_max so the QSS events carry the MMM's steady-state limit; absent = 1 (old behaviour).
cs = getfield_or(getfield_or(veh, 'car', struct()), 'sim', struct());
if isfield(cs, 'ayScale') && ~isempty(cs.ayScale)
    ks = cs.ayScale;
    if isstruct(ks)                                   % piecewise linear in V, held flat outside the calibrated speeds
        kv = interp1(ks.V(:), ks.k(:), min(max(ggv.V, min(ks.V)), max(ks.V)), 'linear');
    else, kv = ks * ones(size(ggv.ay_max)); end
    ggv.ay_max = ggv.ay_max .* reshape(kv, size(ggv.ay_max)); ggv.ayScale = kv;
end
% ---- Simultaneous (V, ay) surface ----
if build_surface
    ggv.surface = build_ggv_surface(veh, V_grid, [], db.engine, ggv.ay_max);
end

% ---- Driver skill (24 Oct 2026): the fraction of the envelope the driver
% uses (car.driver.skill, 1 = the perfect QSS driver). Applied here so every
% consumer of the envelope sees the same driver; a no-op at skill = 1.
if isfield(veh, 'car') && isstruct(veh.car) && isfield(veh.car, 'driver')
    skill = getfield_or(veh.car.driver, 'skill', 1);
    if skill < 1, ggv = applyDriverSkill(ggv, skill); end
end

end

function margin = brakeLockMargin(veh, Fhw, b0)
% T.3.1.2.c: can the hardware lock every wheel? Compare each axle's
% hardware force with its tyres' combined peak at the V = 0 limit-braking
% state (the brake test is at low speed, so no downforce).
[FL, FR, RL, RR] = four_corner_loads(veh, -b0, 0, 0);
[~, xFL] = tire_peak_forces(FL, veh.tire);
[~, xFR] = tire_peak_forces(FR, veh.tire);
[~, xRL] = tire_peak_forces(RL, veh.tire);
[~, xRR] = tire_peak_forces(RR, veh.tire);
margin = Fhw ./ [xFL + xFR, xRL + xRR] - 1;
persistent warned
if any(margin < 0) && isempty(warned)
    warning('build_ggv:brakeLock', ...
        ['Brake hardware cannot lock all four wheels at max pedal force (front margin %+.0f%%, rear %+.0f%%) -- ', ...
         'rule T.3.1.2.c. Check pedal ratio / master-cylinder bores / pad mu (placeholders).'], 100*margin(1), 100*margin(2));
    warned = true;
end
end

function warnTireLoadRange(veh, dl)
% The linear load-sensitivity model in tires/tire_mu.m makes peak force
% per tire stop INCREASING above Fz = Fz0*(1+s)/(2s). With the placeholder
% coefficients that load is inside the operating range, so extra load
% (aero, load transfer, mass) is credited with almost no grip there. This
% is a property of the placeholder tire data, reported once per session.
persistent warned
if ~isempty(warned), return; end
tp = veh.tire;
if isfield(tp, 'model') && ~strcmp(tp.model, 'linear'), return; end   % MF model has no saturation
FzPeakY = tp.Fz0 * (1 + tp.muy_sens) / (2 * tp.muy_sens);
FzMax = max([dl.Fz_FL(:); dl.Fz_FR(:); dl.Fz_RL(:); dl.Fz_RR(:)]);
if FzMax > FzPeakY
    warning('build_ggv:tireLoadRange', ...
        ['Tire placeholder note: with muy0=%.2f, muy_sens=%.2f, Fz0=%.0f N, peak lateral force per tire ', ...
         'stops rising above %.0f N, but loads up to %.0f N occur in this envelope -- extra load earns ', ...
         'no extra grip there. Replace tires/tire_params_default.m with fitted TTC data when available ', ...
         '(shown once per session).'], tp.muy0, tp.muy_sens, tp.Fz0, FzPeakY, FzMax);
    warned = true;
end
end
