function [u, d] = tcQssUtil(veh, V)
%TCQSSUTIL Share of the driven axle's peak traction an ignition-cut traction
% control holds on average, for the QSS acceleration limit (8 Nov 2026,
% DESIGN.md sec 2.4). Replaces tractionUtil.m's fixed 0.97 when
% car.powertrain.control.model = 'physics' (the default) and TC is on.
%
% CONTRACT
%   [u, d] = tcQssUtil(veh, V)
%   veh : build_vehicle output (veh.car.powertrain.control -> ecuParams; veh.tire MF 5.2; engine / driveline)
%   V   : speed [m/s], any size
%   u   : utilisation in (0, 1], same size as V
%   d   : diagnostics (same size): .dKappa (slip band width), .dKappaOvershoot, .dKappaDither, .excessTorque_Nm,
%         .tauEff_s, .Ieff_kgm2, .gear, .traction_N
% MODEL. The controller keeps the driven wheels near the target slip kappa*, but every correction arrives a total
% delay tau later (ECU period / 2 + delay + one firing + filter + the cut-pattern average, ecuTractionControl.m) plus
% the tyre's own build-up sigma_x / V (relaxation length, Heissing & Ersoy 2011 eq 2.90-2.91). Over that time the
% torque the engine has in EXCESS of the axle's traction, dT = (F_engine - F_traction) r, spins the wheels up by
% d_omega = dT tau / I_eff, i.e. a slip overshoot dK_ex = dT tau r / (I_eff V) above the target. While TC is cutting
% (dT > 0) the quantised request dithers between levels one step (T_wheel / cutLevels) apart: +-dK_q, half a step's
% excursion. The tyre works over [kappa* - dK_q, kappa* + dK_ex + dK_q] and the mean force is the average of the
% normalised slip curve g(kappa / kappa_peak) (lsdSlipShape.m) over that band: u = mean g. (A target BELOW the peak
% can gain from the overshoot - the band then reaches the peak; at a target AT the peak every delay costs force.) Ideal control (tau -> 0) gives u = g(kappa*/kappa_peak) (0.97 at
% kappa* = 0.10 on the prior tyre); a long delay at low speed drifts towards the sliding level. I_eff = the two
% driven wheels + eta Ie G^2 once the clutch is engaged. A first-order estimate of a limit cycle: calibrate the delay
% terms against maneuverLaunch.m (VERIFY.md) and against logged wheel speeds.
car = getfield_or(veh, 'car', struct());
E = ecuParams(getfield_or(getfield_or(car, 'powertrain', struct()), 'control', []));
r = veh.wheel_radius; m = veh.mass_total; g0 = 9.81;
sh = lsdSlipShape(veh.tire);
[Fe, ~, gear, slipping] = wheel_force_at_speed(V, veh.engine, veh.driveline, r);
G = gear_total_ratio(gear, veh.driveline);
eta = veh.driveline.driveline_efficiency;
Ie = getfield_or(veh.driveline, 'crank_inertia_kgm2', 0); Iw = getfield_or(veh, 'wheel_inertia_kgm2', 0.2);
Ieff = 2 * Iw + eta * Ie .* G.^2 .* ~slipping;
rpm = V ./ r .* G * 60 / (2 * pi);
rpm(slipping) = veh.engine.launch_rpm;
rpm = max(rpm, 1000);
firing = 30 ./ rpm;
tauTot = E.ecuPeriod_s / 2 + E.ecuDelay_s + firing + E.wheelSpeedFilter_s + max(E.cutLevels, 1) * firing / 2;
Vd = max(V, E.vMinRef_mps);
sigx = getfield_or(veh.tire, 'sigma_x0', 0.15);
tauEff = tauTot + sigx ./ Vd;
% driven-axle traction with the squat transfer (two fixed-point passes on a = F / m)
layout = upper(veh.drive_layout);
w = veh.weight_dist_front; h = veh.cg_height; L = veh.wheelbase;
switch layout
    case 'RWD', W0 = m * g0 * (1 - w); sgn = +1;
    case 'FWD', W0 = m * g0 * w; sgn = -1;
    otherwise, W0 = m * g0; sgn = 0;
end
a = zeros(size(V)); Ftr = zeros(size(V));
for it = 1:3
    Wd = max(W0 + sgn * m * a * h / L, 1);
    [~, Fx1] = tire_peak_forces(Wd / 2, veh.tire);
    Ftr = 2 * Fx1;
    a = Ftr / m;
end
dT = max(Fe - Ftr, 0) * r;
Tw = Fe * r;                                               % wheel torque at full throttle
dKq = zeros(size(V));
if E.cutLevels > 0, dKq = 0.5 * (Tw / E.cutLevels) .* tauTot * r ./ (Ieff .* Vd); end
dKq(dT <= 0) = 0;                                          % TC idle (engine-limited): no cut, no dither
dKex = dT .* tauEff * r ./ (Ieff .* Vd);                   % overshoot above the target before a cut lands
dK = dKex + 2 * dKq;                                       % total band width (diagnostic)
tgt = E.slipTarget * ones(size(V));
if E.launch, tgt(slipping) = E.launchSlipTarget; end
u = zeros(size(V));
gf = @(x) interp1(sh.u, sh.g, min(abs(x), sh.u(end)), 'linear');
for i = 1:numel(V)
    k0 = max(tgt(i) - dKq(i), 0) / sh.kappaPeak; k1 = (tgt(i) + dKex(i) + dKq(i)) / sh.kappaPeak;
    if k1 - k0 < 1e-6
        u(i) = gf(k0);
    else
        uu = linspace(k0, k1, 200);
        u(i) = trapz(uu, gf(uu)) / (k1 - k0);
    end
end
u = min(max(u, 0.05), 1);
d = struct('dKappa', dK, 'dKappaOvershoot', dKex, 'dKappaDither', dKq, 'excessTorque_Nm', dT, 'tauEff_s', tauEff, 'Ieff_kgm2', Ieff, 'gear', gear, 'traction_N', Ftr);
end
