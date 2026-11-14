function [ay_max, d] = solve_ay_limit(veh, V)
%SOLVE_AY_LIMIT Steady-state lateral-acceleration limit at speed(s) V with
% yaw-moment equilibrium, 4-corner load transfer and drag thrust.
%
%   [ay_max, d] = solve_ay_limit(veh, V)
%   V      : speed(s) [m/s], any size (vectorized)
%   ay_max : largest steady lateral acceleration [m/s^2] the car can hold
%   d      : diagnostics at ay_max (same size as V):
%       d.Fy_front_cap, d.Fy_rear_cap : axle peak lateral capacities [N]
%           (every tire at its own peak, driven axle already reduced by
%           the thrust needed to hold speed against drag/rolling resistance)
%       d.front_limited : true where the FRONT axle saturates first
%           (limit understeer); false = rear saturates first (oversteer)
%       d.Fz_FL/FR/RL/RR : tire loads at ay_max [N]
%       d.diffMz_Nm : the differential's yaw moment at ay_max [N m] (> 0 into the turn; 0 with the capacity model)
%
% PHYSICS (added 2026-09-24, solver code review finding L2). In steady
% cornering the yaw moments about the CG must balance, which FIXES how the
% total lateral force m*ay is shared between the axles:
%     Fy_front = m*ay*(b/L) = m*ay*weight_dist_front
%     Fy_rear  = m*ay*(a/L) = m*ay*(1 - weight_dist_front)
% so the car is limited by whichever axle runs out first:
%     ay_max = max ay such that  Fy_front_cap(ay) >= m*ay*w
%                           and  Fy_rear_cap(ay)  >= m*ay*(1-w)
% (capacities depend on ay through lateral load transfer, so this is
% solved by bisection -- feasibility only gets harder as ay rises). The
% previous build_ggv.m loop used ay = sum(all four tire peaks)/m, which is
% only reachable if the car happens to be perfectly balanced; it overstated
% ay_max by 2.5% (default LLTD) to 8% (LLTD 0.30) and made LLTD_front
% almost irrelevant to grip.
%
% The driven axle must also hold speed: it supplies F_res = drag + rolling
% resistance longitudinally, which consumes part of its friction ellipse
% (exponent veh.tire.ellipse_exp) -- so the apex speed from this limit is
% one the car can actually sustain.
%
% See also: build_ggv.m, solve_ax_limits.m, four_corner_loads.m.

g  = 9.81;
m  = veh.mass_total;
w  = veh.weight_dist_front;
tp = veh.tire;
nE = tp.ellipse_exp;
Crr = getfield_or(veh, 'rolling_resistance_coeff', 0);
layout = upper(veh.drive_layout);

sz = size(V);
V = V(:)';
% differential (8 Nov 2026): the kinematic model (lsdQssAxle.m) splits the drag-holding force between the driven
% wheels by the diff STATE at this speed and ay, each wheel's lateral capacity shrinks by its OWN longitudinal force,
% and the diff yaw moment shifts the yaw-balanced lateral shares (preload / coast locking -> turn-in / mid-corner
% understeer, Gadola et al. 2021; Heissing & Ersoy 2011 sec 3.2.2.2). Default for diff_type 'clutchpack'.
dtp = veh.driveline.diff_type;
if strcmpi(dtp, 'clutchpack'), mdl = 'kinematic'; else, mdl = 'capacity'; end
useKin = strcmpi(getfield_or(veh.driveline, 'qssDiffModel', mdl), 'kinematic');
if useKin
    if strcmp(layout, 'AWD'), error('solve_ay_limit:kinAWD', 'The kinematic diff model covers one driven axle (RWD / FWD).'); end
    Ldiff = lsdFromDriveline(veh.driveline, veh.wheel_radius); shp = lsdSlipShape(tp);
    if strcmp(layout, 'RWD'), tDr = veh.track_rear; else, tDr = veh.track_front; end
end
diffMz = zeros(size(V));
[Fdown, Fdrag, ~, cop] = aero_converged(veh, V, 0);   % at the ride heights the downforce gives (14 Oct 2026)
veh.aero.CoP_front_frac = cop;                           % per speed, for four_corner_loads and camber_to_ground
Fres = Fdrag + Crr .* (m*g + Fdown);

% bracket: [0, generous upper bound from the unbalanced sum of peaks]
[a0, b0, c0, e0] = four_corner_loads(veh, zeros(size(V)), zeros(size(V)), Fdown);
cOpt = getfield_or(tp, 'camber_optimum_deg', 3.0) * getfield_or(tp, 'camber_stiffness_per_deg', 0);
hi = 1.6 * (1 + cOpt) * (tire_peak_forces(a0, tp) + tire_peak_forces(b0, tp) + ...
             tire_peak_forces(c0, tp) + tire_peak_forces(e0, tp)) / m;   % generous: best-case camber + load-sensitivity gain
lo = zeros(size(V));
for it = 1:50
    mid = 0.5 * (lo + hi);
    ok = feasible(mid);
    lo(ok) = mid(ok);
    hi(~ok) = mid(~ok);
end
ay_max = lo;

[~, Fyf, Fyr, FL, FR, RL, RR] = feasible(ay_max);
d.Fy_front_cap = reshape(Fyf, sz);
d.Fy_rear_cap  = reshape(Fyr, sz);
slackF = Fyf ./ max(m * ay_max * w - diffMz / veh.wheelbase, eps);         % diffMz = 0 unless the kinematic diff model
slackR = Fyr ./ max(m * ay_max * (1 - w) + diffMz / veh.wheelbase, eps);
d.front_limited = reshape(slackF <= slackR, sz);
d.Fz_FL = reshape(FL, sz); d.Fz_FR = reshape(FR, sz);
d.Fz_RL = reshape(RL, sz); d.Fz_RR = reshape(RR, sz);
d.diffMz_Nm = reshape(diffMz, sz);                        % kinematic diff model: yaw moment at ay_max (> 0 into the turn)
ay_max = reshape(ay_max, sz);

    function [ok, Fyf, Fyr, FL, FR, RL, RR] = feasible(ay)
        [FL, FR, RL, RR, ~, ~, over] = four_corner_loads(veh, zeros(size(ay)), ay, Fdown);
        [cFL, cFR, cRL, cRR] = camber_to_ground(veh, ay, 0, Fdown);   % static camber + roll + aero heave + compliance, per wheel (8 Oct 2026)
        [yFL, xFL] = tire_peak_forces(FL, tp, cFL);
        [yFR, xFR] = tire_peak_forces(FR, tp, cFR);
        [yRL, xRL] = tire_peak_forces(RL, tp, cRL);
        [yRR, xRR] = tire_peak_forces(RR, tp, cRR);
        Fyf = yFL + yFR;
        Fyr = yRL + yRR;
        if useKin
            if strcmp(layout, 'RWD')
                D = lsdQssAxle(xRL, xRR, RL, RR, Fres, V, ay, tDr, Ldiff, shp);
                Fyr = yRL .* ellipseLeft(abs(D.FA) ./ max(xRL, eps), nE) + yRR .* ellipseLeft(abs(D.FB) ./ max(xRR, eps), nE);
            else
                D = lsdQssAxle(xFL, xFR, FL, FR, Fres, V, ay, tDr, Ldiff, shp);
                Fyf = yFL .* ellipseLeft(abs(D.FA) ./ max(xFL, eps), nE) + yFR .* ellipseLeft(abs(D.FB) ./ max(xFR, eps), nE);
            end
            Mz = D.Mz; diffMz = Mz;
            L_ = veh.wheelbase;
            ok = (Fyf >= m .* ay .* w - Mz ./ L_) & (Fyr >= m .* ay .* (1 - w) + Mz ./ L_) & ~over & (D.Fcap >= Fres);
            return
        end
        dt  = veh.driveline.diff_type;
        tbr = veh.driveline.diff_torque_bias_ratio;
        switch layout
            case 'RWD'
                Fyr = Fyr .* ellipseLeft(Fres ./ max(differential_axle_force(xRL, xRR, dt, tbr), eps), nE);
            case 'FWD'
                Fyf = Fyf .* ellipseLeft(Fres ./ max(differential_axle_force(xFL, xFR, dt, tbr), eps), nE);
            case 'AWD'
                u = Fres ./ max(differential_axle_force(xFL, xFR, dt, tbr) + ...
                                differential_axle_force(xRL, xRR, dt, tbr), eps);
                Fyf = Fyf .* ellipseLeft(u, nE);
                Fyr = Fyr .* ellipseLeft(u, nE);
            otherwise
                error('solve_ay_limit:badDriveLayout', 'veh.drive_layout must be RWD, FWD or AWD.');
        end
        ok = (Fyf >= m .* ay .* w) & (Fyr >= m .* ay .* (1 - w)) & ~over;
    end
end

function f = ellipseLeft(u, n)
% fraction of lateral capacity left when a fraction u of the longitudinal
% capacity is in use (friction ellipse of exponent n); 0 once u >= 1
u = min(max(u, 0), 1);
f = real((1 - u.^n).^(1/n));
end
