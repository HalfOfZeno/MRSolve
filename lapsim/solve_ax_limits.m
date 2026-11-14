function [ax_accel, ax_brake, d] = solve_ax_limits(veh, V, ay, eng)
%SOLVE_AX_LIMITS Maximum forward acceleration and maximum braking
% deceleration at speed V while simultaneously holding lateral
% acceleration ay -- the single physics kernel behind BOTH build_ggv.m's
% pure-axis limits (ay = 0) and build_ggv_surface.m's (V, ay) grid, so the
% two can never disagree (they did, by up to 4.3% at ay = 0, before this).
%
%   [ax_accel, ax_brake, d] = solve_ax_limits(veh, V, ay)
%   [ax_accel, ax_brake, d] = solve_ax_limits(veh, V, ay, eng)
%   V, ay     : speed [m/s] and lateral acceleration [m/s^2] (|ay| used);
%               same size, or either one scalar (vectorized)
%   eng       : OPTIONAL engine table returned as d.engine by an earlier
%               call covering the same speeds -- skips re-evaluating the
%               engine model (the expensive part of a GGV build)
%   ax_accel  : max forward acceleration [m/s^2]; negative only where the
%               car cannot hold its speed (coast-down above terminal speed)
%   ax_brake  : max braking deceleration MAGNITUDE [m/s^2], >= 0
%   d         : diagnostics at the braking solution (same size):
%       d.brake_front_binding : front axle is the one at its limit
%       d.brake_utilization   : achieved tyre braking force / (front + rear
%                               tyre budgets) -- 1 = the fixed bias happens
%                               to be ideal here
%       d.brake_hw_limited_front/_rear : brake HARDWARE (not tyre) caps it
%       d.brake_hw_axle_force_N : [front rear] hardware caps [N]
%       d.engine : engine table (fields V, F, mEq) for reuse via eng
%       d.diffMz_Nm, d.diffState : kinematic diff model only - the diff yaw moment (> 0 into the turn) and state
%           (0 locked, +1 / -1 slipping to the inner / outer wheel) at the ACCELERATION limit (lsdQssAxle.m)
%
% PHYSICS (rewritten 2026-09-24, solver code review findings L2/L4/L14).
% For a trial ax the 4-corner loads come from four_corner_loads.m (squat /
% dive + lateral transfer + aero, pitch-sensitive if enabled). Then:
%   * Lateral: yaw-moment equilibrium fixes each axle's lateral force,
%     Fy_f = m*ay*w and Fy_r = m*ay*(1-w) (w = weight_dist_front); the
%     share of that axle's peak lateral capacity it uses, u, leaves a
%     longitudinal budget Fx_cap*(1 - u^n)^(1/n) on that axle (friction
%     ellipse, n = veh.tire.ellipse_exp) -- per AXLE, not the old
%     vehicle-level ratio.
%   * Acceleration: the driven axle's budget (through the differential,
%     driveline/differential_axle_force.m) must cover m*ax + drag +
%     rolling resistance + the force the undriven tyres need to spin their
%     wheels up; the ENGINE must cover (m + rotating-inertia equivalent
%     mass)*ax + drag + rolling resistance. Rotating inertia: all four
%     wheels (veh.wheel_inertia_kgm2 each) plus the engine side
%     (veh.driveline.crank_inertia_kgm2 reflected through the current gear,
%     m_eq = eta*I*(G/r)^2 -- eta because the torque spent spinning up the
%     crank is taken before the driveline losses that wheel_force_at_speed.m
%     already applies) -- except during launch clutch slip, when the engine
%     is decoupled.
%   * Braking: fixed proportioning, front = brake_bias_front of the total
%     tyre braking force; each axle must stay within its own tyre budget
%     AND its brake-hardware capacity (sim/brake_torque_capacity.m), the
%     hardware also having to decelerate that axle's wheel inertia. Equal
%     left/right line pressure means an axle's tyre budget is 2x its
%     lighter-loaded wheel's (inside wheel locks first) -- no ABS/torque
%     vectoring, consistent with the rules' plain hydraulic system.
%   Every constraint only gets harder as |ax| grows (feasible set is an
%   interval starting at 0: demand rises at m per unit ax, while the
%   loaded axle's budget grows only at ~mu*m*h/L), so each limit is found
%   by BISECTION on a bracket that is widened until its top is infeasible.
%   Neglected: engine inertia / engine braking during braking (driver
%   declutches), transient pitch/roll dynamics, and the tiny difference
%   between splitting the TYRE force by brake_bias_front (done here) and
%   splitting the hydraulic TORQUE (which also spins down each axle's
%   wheels) -- the wheel-inertia share is ~1% of the braking force. This
%   replaces the old fixed-point iterations, whose braking loop never
%   converged: when the rear axle limits, the map has slope -0.87 to -0.98,
%   so it oscillated in a 2-cycle and returned whichever side iteration
%   15 (or 10) landed on -- up to +/-2% error and a 4.3% mismatch between
%   the 1-D envelope and the surface at ay = 0.
%
% See also: solve_ay_limit.m, build_ggv.m, build_ggv_surface.m.

g   = 9.81;
m   = veh.mass_total;
w   = veh.weight_dist_front;
tp  = veh.tire;
nE  = tp.ellipse_exp;
Crr  = getfield_or(veh, 'rolling_resistance_coeff', 0);
Iw   = getfield_or(veh, 'wheel_inertia_kgm2', 0);
Ie   = getfield_or(veh.driveline, 'crank_inertia_kgm2', 0);
r    = veh.wheel_radius;
bias = veh.brake_bias_front;
dt   = veh.driveline.diff_type;
tbr  = getfield_or(veh.driveline, 'diff_torque_bias_ratio', NaN);
layout = upper(veh.drive_layout);
if ~any(strcmp(layout, {'RWD', 'FWD', 'AWD'}))
    error('solve_ax_limits:badDriveLayout', 'veh.drive_layout must be RWD, FWD or AWD (got ''%s'').', veh.drive_layout);
end
% differential model (8 Nov 2026): 'kinematic' = the driven axle's diff STATE is solved at each trial ax
% (powertrain/driveline/lsdQssAxle.m: locked / slipping to the slower wheel, the turn's t/R wheel-speed difference,
% ramp + preload locking law) and its yaw moment shifts the lateral load between the axles; 'capacity' = the legacy
% axle-capacity formula (differential_axle_force.m). Default: kinematic for 'clutchpack', capacity otherwise
% (veh.driveline.qssDiffModel overrides, e.g. to compare open / spool / clutch-pack on the same footing).
[useKin, Ldiff, shp, tDr] = kinDiffSetup(veh, dt, layout, r, tp);
Lwb = veh.wheelbase;

% --- broadcast inputs ---
if isscalar(V) && ~isscalar(ay), V = V * ones(size(ay)); end
if isscalar(ay) && ~isscalar(V), ay = ay * ones(size(V)); end
sz = size(V);
V = V(:)'; ay = abs(ay(:))';

% --- engine thrust and equivalent mass (per unique speed) ---
[Vu, ~, iu] = unique(V);
iu = iu(:)';
useTable = nargin >= 4 && ~isempty(eng);
if useTable
    [tf, loc] = ismember(Vu, eng.V);
    useTable = all(tf);
end
if useTable
    Fe_u = eng.F(loc);  mEngEq_u = eng.mEq(loc);
else
    [Fe_u, ~, gear_u, slip_u] = wheel_force_at_speed(Vu, veh.engine, veh.driveline, r);
    G_u = gear_total_ratio(gear_u, veh.driveline);
    mEngEq_u = veh.driveline.driveline_efficiency .* Ie .* (G_u ./ r).^2 .* ~slip_u;
end
Feng   = Fe_u(iu);
mEff   = m + 4 * Iw / r^2 + mEngEq_u(iu);   % what the ENGINE has to accelerate
nUndriven = 2 * strcmp(layout, 'RWD') + 2 * strcmp(layout, 'FWD');   % wheels spun up by tyre drag
mSpin  = nUndriven * Iw / r^2;
[FhwF, FhwR] = brake_torque_capacity(veh);
mSpinAxle = 2 * Iw / r^2;                % one axle's wheels, decelerated by its brakes

% --- traction utilisation (2 Nov 2026): the share of the driven axle's tyre
% budget the driver / traction control / launch control actually holds
% (powertrain/tractionUtil.m; 1 = the ideal slip every node, the old model)
tUtil = tractionUtil(veh, V);
% --- acceleration limit ---
lo = zeros(size(V));
hi = widenBracket(@accelOK, 2.5 * g * ones(size(V)));
for it = 1:45
    mid = 0.5 * (lo + hi);
    ok = accelOK(mid);
    lo(ok) = mid(ok); hi(~ok) = mid(~ok);
end
% Where the car cannot even HOLD its speed (above its terminal speed, or
% past the rev limiter) the limit is a coast-down: drive force minus drag
% and rolling resistance, negative (2026-09-24, review R3-L5 -- it used
% to be floored at 0, so such a car held speed instead of slowing).
cant = ~accelOK(zeros(size(V)));
if any(cant)
    [c0, Fres0] = axleCaps(zeros(size(V)));
    if useKin
        drive = kinBudget(c0, Fres0);
    else
        switch layout
            case 'RWD', drive = c0.dR .* c0.leftR;
            case 'FWD', drive = c0.dF .* c0.leftF;
            otherwise,  drive = c0.dF .* c0.leftF + c0.dR .* c0.leftR;
        end
    end
    coast = min((Feng - Fres0) ./ mEff, (drive - Fres0) ./ (m + mSpin));
    lo(cant) = min(coast(cant), 0);
end
ax_accel = reshape(lo, sz);
if useKin
    [cA, FresA] = axleCaps(lo);
    [~, ~, DA] = kinBudget(cA, m .* lo + FresA + mSpin .* lo);
    d.diffMz_Nm = reshape(DA.Mz, sz); d.diffState = reshape(DA.state, sz);   % at the acceleration limit
end

% --- braking limit ---
lo = zeros(size(V));
hi = widenBracket(@brakeOK, 4.0 * g * ones(size(V)));
for it = 1:45
    mid = 0.5 * (lo + hi);
    ok = brakeOK(mid);
    lo(ok) = mid(ok); hi(~ok) = mid(~ok);
end
ax_brake = reshape(lo, sz);

[~, dd] = brakeOK(lo);
d.brake_front_binding    = reshape(dd.frontBinding, sz);
d.brake_utilization      = reshape(dd.util, sz);
d.brake_hw_limited_front = reshape(dd.hwF, sz);
d.brake_hw_limited_rear  = reshape(dd.hwR, sz);
d.brake_hw_axle_force_N  = [FhwF, FhwR];
d.engine = struct('V', Vu, 'F', Fe_u, 'mEq', mEngEq_u);

    function [c, Fres] = axleCaps(ax)
        % tyre capacities at the trial (ax, ay) state
        [Fdn, Fdr, ~, copA] = aero_converged(veh, V, ax);      % ride-height-converged aero (14 Oct 2026)
        vehA = veh; vehA.aero.CoP_front_frac = copA;
        Fres = Fdr + Crr .* (m*g + Fdn);
        [FL, FR, RL, RR, ~, ~, over] = four_corner_loads(vehA, ax, ay, Fdn);
        [cFL, cFR, cRL, cRR] = camber_to_ground(vehA, ay, ax, Fdn);   % + aero heave, braking / traction pitch and compliance camber (8 Oct 2026)
        [yFL, xFL] = tire_peak_forces(FL, tp, cFL);
        [yFR, xFR] = tire_peak_forces(FR, tp, cFR);
        [yRL, xRL] = tire_peak_forces(RL, tp, cRL);
        [yRR, xRR] = tire_peak_forces(RR, tp, cRR);
        uF = m .* ay .* w       ./ max(yFL + yFR, eps);    % lateral utilisation per axle
        uR = m .* ay .* (1 - w) ./ max(yRL + yRR, eps);
        c.latOK = (uF <= 1) & (uR <= 1) & ~over;
        c.leftF = ellipseLeft(uF, nE);
        c.leftR = ellipseLeft(uR, nE);
        % Braking: fixed hydraulic proportioning puts the SAME pressure on
        % both wheels of an axle, so the lightly loaded inside wheel reaches
        % its limit (locks) first -> axle capacity 2*min(left, right), the
        % brake-side twin of an open differential (review R1-L4).
        c.xF = 2 * min(xFL, xFR);  c.xR = 2 * min(xRL, xRR);
        if useKin
            c.dF = xFL + xFR; c.dR = xRL + xRR;           % not used for drive in kinematic mode (kinBudget)
        else
            c.dF = differential_axle_force(xFL, xFR, dt, tbr); % driven through the diff
            c.dR = differential_axle_force(xRL, xRR, dt, tbr);
        end
        c.yF = yFL + yFR; c.yR = yRL + yRR; c.over = over;
        c.xFL = xFL; c.xFR = xFR; c.xRL = xRL; c.xRR = xRR; c.FL = FL; c.FR = FR; c.RL = RL; c.RR = RR;
    end

    function [budget, latOK, D] = kinBudget(c, Fdem)
        % the driven axle through the diff STATE at the demanded force; the diff yaw moment D.Mz (> 0 into the
        % turn) moves lateral force between the axles: Fy_f = (m ay b - Mz)/L, Fy_r = (m ay a + Mz)/L
        Mz = zeros(size(V));
        for pass = 1:2
            uF = (m .* ay .* w - Mz ./ Lwb) ./ max(c.yF, eps);
            uR = (m .* ay .* (1 - w) + Mz ./ Lwb) ./ max(c.yR, eps);
            lF = ellipseLeft(uF, nE); lR = ellipseLeft(uR, nE);
            if strcmp(layout, 'RWD')
                D = lsdQssAxle(c.xRL .* lR, c.xRR .* lR, c.RL, c.RR, Fdem, V, ay, tDr, Ldiff, shp);
            else
                D = lsdQssAxle(c.xFL .* lF, c.xFR .* lF, c.FL, c.FR, Fdem, V, ay, tDr, Ldiff, shp);
            end
            Mz = D.Mz;
        end
        latOK = (uF <= 1) & (uR <= 1) & ~c.over;
        budget = D.Fcap;
    end

    function ok = accelOK(ax)
        [c, Fres] = axleCaps(ax);
        needTyre = m .* ax + Fres + mSpin .* ax;
        if useKin
            [budget, latOK] = kinBudget(c, needTyre);
            ok = latOK & (needTyre <= tUtil .* budget) & (Feng >= mEff .* ax + Fres);
            return
        end
        switch layout
            case 'RWD', budget = c.dR .* c.leftR;
            case 'FWD', budget = c.dF .* c.leftF;
            otherwise,  budget = c.dF .* c.leftF + c.dR .* c.leftR;
        end
        ok = c.latOK & (needTyre <= tUtil .* budget) & (Feng >= mEff .* ax + Fres);
    end

    function [ok, dd] = brakeOK(b)
        [c, Fres] = axleCaps(-b);
        Ftyre = max(m .* b - Fres, 0);      % tyre braking force (drag/rr do the rest)
        needF = bias .* Ftyre;  needR = (1 - bias) .* Ftyre;
        budF = c.xF .* c.leftF; budR = c.xR .* c.leftR;
        hwF = FhwF - mSpinAxle .* b;        % hardware also decelerates the wheels
        hwR = FhwR - mSpinAxle .* b;
        ok = c.latOK & (needF <= min(budF, hwF)) & (needR <= min(budR, hwR));
        if nargout > 1
            dd.frontBinding = needF ./ max(min(budF, hwF), eps) >= needR ./ max(min(budR, hwR), eps);
            dd.util = Ftyre ./ max(budF + budR, eps);
            dd.hwF = hwF < budF;
            dd.hwR = hwR < budR;
        end
    end
end

function [useKin, Ldiff, shp, tDr] = kinDiffSetup(veh, dt, layout, r, tp)
% which QSS differential model, and its ingredients (shared with solve_ay_limit.m's logic)
if strcmpi(dt, 'clutchpack'), def = 'kinematic'; else, def = 'capacity'; end
mdl = lower(getfield_or(veh.driveline, 'qssDiffModel', def));
if ~any(strcmp(mdl, {'kinematic', 'capacity'})), error('solve_ax_limits:qssDiffModel', 'qssDiffModel must be ''kinematic'' or ''capacity''.'); end
useKin = strcmp(mdl, 'kinematic');
Ldiff = []; shp = []; tDr = [];
if strcmpi(dt, 'clutchpack') && ~useKin
    error('solve_ax_limits:clutchpack', 'diff_type ''clutchpack'' needs qssDiffModel = ''kinematic'' (it has no single TBR).');
end
if useKin
    if strcmp(layout, 'AWD'), error('solve_ax_limits:kinAWD', 'The kinematic diff model covers one driven axle (RWD / FWD).'); end
    Ldiff = lsdFromDriveline(veh.driveline, r);
    shp = lsdSlipShape(tp);
    if strcmp(layout, 'RWD'), tDr = veh.track_rear; else, tDr = veh.track_front; end
end
end

function hi = widenBracket(isOK, hi)
% double the upper end wherever it is still feasible (never needed with the
% default car -- 2.5 g accel / 4 g braking -- but keeps the bisection valid
% for a high-downforce configuration)
for k = 1:8
    ok = isOK(hi);
    if ~any(ok), return; end
    hi(ok) = 2 * hi(ok);
end
end

function f = ellipseLeft(u, n)
% fraction of longitudinal capacity left when a fraction u of the lateral
% capacity is in use (friction ellipse of exponent n); 0 once u >= 1
u = min(max(u, 0), 1);
f = real((1 - u.^n).^(1/n));
end
