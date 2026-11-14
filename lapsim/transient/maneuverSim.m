function res = maneuverSim(car, man, opts)
%MANEUVERSIM Time-domain manoeuvre on the 7-DOF two-track transient model:
% a path to follow (closed-loop driver) or an open-loop steer programme,
% with a speed target held by a throttle / brake controller. This is the
% engine behind maneuverStepSteer, maneuverSlalom and maneuverTrailBrake;
% the lap simulation (transientLapSim.m) uses the same model and the same
% steering law but takes its targets from the QSS lap.
%
%   res = maneuverSim(car, man)
%   res = maneuverSim(car, man, opts)
%     man.name       label
%     man.V0         initial speed [m/s] (straight running, trimmed)
%     man.tEnd       duration [s]
%     man.path       [] for open-loop steer, or struct with x, y, heading,
%                    kappa, s (open path, x forward) - the driver follows it
%     man.steerFcn   @(t) road-wheel steer [rad] (open loop, when path is [])
%     man.speedFcn   @(t, s) target speed [m/s] (default: hold V0)
%     man.stopWhen   @(t, x, o, sC) true to end early (optional)
%     man.initialSideslip_deg  start with this chassis sideslip (default 0)
%     opts.veh, opts.M  reuse a built vehicle / model
%     opts.dt        integration step [s] (default 0.002, RK4)
%     opts.log_dt    logging interval [s] (default 0.005)
%     opts.useMex    use transientStep_mex when available (default true)
%     opts.maxSteer_deg  driver steer limit (default max(rack limit, 20))
%
%   res.t, res.X, res.Y, res.psi, res.u, res.v, res.r, res.beta_deg,
%   res.phi_deg, res.theta_deg, res.z, res.delta_deg, res.e_lat, res.s,
%   res.gear, res.throttle, res.brake, res.rpm, res.ax, res.ay, res.V,
%   res.Vt, res.alpha_deg / kappa / camber_deg / travel_mm / Fx / Fy / Fz
%   (4 x n, FL FR RL RR), res.util (4 x n friction-ellipse utilisation of
%   each tyre), res.utilFront / utilRear (load-weighted axle utilisation),
%   res.M (the model), res.man, res.completed, res.spun (|beta| > 30 deg), res.FzLink (4 x n, the force the suspension
%   puts on each wheel = on the chassis, N), res.zu (4 x n unsprung heave, m; zeros on the 28-state model)
%   res.tcCut / res.tcSlip (1 x n): the ECU's realised ignition cut and its slip estimate (8 Nov 2026,
%   powertrain/control/ecuTractionControl.m; car.powertrain.control - TC / LC off when absent: the driver's own slip
%   limiter acts instead, as before)
if nargin < 3 || isempty(opts), opts = struct(); end
dt = getfield_or(opts, 'dt', 0.002);
logDt = getfield_or(opts, 'log_dt', 0.005);
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
if isempty(car), car = veh.car; end                 % the car argument wins (2026-10-05 review: a thermal / compliance / damper edit on car was dropped when opts.veh was passed)
M = getfield_or(opts, 'M', []); if isempty(M), M = transientBuildModel(car, veh); end
if isfield(opts, 'maxSteer_deg') && ~isempty(opts.maxSteer_deg), M.maxSteer = deg2rad(opts.maxSteer_deg); end
M.useMex = getfield_or(opts, 'useMex', true) && transientMexOk(M);
if M.useMex, step = @transientStep_mex; else, step = @transientStep; end
V0 = man.V0; tEnd = man.tEnd;
path = getfield_or(man, 'path', []);
openLoop = isempty(path);
steerFcn = getfield_or(man, 'steerFcn', @(t) 0);
speedFcn = getfield_or(man, 'speedFcn', @(t, s) V0);
stopWhen = getfield_or(man, 'stopWhen', []);
if ~openLoop
    xT = path.x(:)'; yT = path.y(:)'; hT = path.heading(:)'; kT = path.kappa(:)'; sT = path.s(:)'; Ltr = sT(end);
end
FbrkCap = sum(M.TbrakeMax) / M.R;                       % N at full pedal
alphaPk = peakSlipAngle(M.tp, 0.5 * (M.Ws(1) + M.Wu(1)) * 1.6) + 0.5;
kappaPk = peakSlipRatio(M.tp, (M.Ws(3) + M.Wu(3)) * 1.3);

% ---- initial state: straight running at V0 ----
x = zeros(M.nStates, 1);
if ~openLoop, x(1) = xT(1); x(2) = yT(1); x(3) = hT(1); end
b0 = deg2rad(getfield_or(man, 'initialSideslip_deg', 0));
x(4) = V0 * cos(b0); x(5) = V0 * sin(b0);                 % optional initial sideslip (disturbance tests)
Fdown = 0.5 * M.rho * V0^2 * M.CLA;
kw0 = lut1m(M.trvGrid0, M.trvGridD, M.kwTab, [0 0 0 0]);
x(7) = -Fdown / sum(kw0);
x(13:16) = V0 / M.R;
x(25:28) = getfield_or(man, 'tyreT0_C', M.tyreTopt);     % manoeuvres start on warm tyres unless told otherwise
gear = max(1, round(lut1(M.vGrid0, M.vGridD, M.gearLUT, max(V0, 0.3))));
delta = 0; dFilt = 0; thr = 0; brk = 0; intV = 0; intE = 0; cutTimer = 0;
idx = 1; sC = 0; kPrev = zeros(1, 4); aPrev = zeros(1, 4); FzPrev = M.Ws + M.Wu; FxPrev = 0; aFf = 0; thrLim = 1; brkLim = 1; steerSat = 0; eLat = 0;
if V0 < 2, thrLim = 0.6; end                              % standing start: feed the throttle in
% ECU traction / launch control (8 Nov 2026): with TC on the driver trusts it - no driver slip limiter on the
% driven wheels - and with launch control on a standing start is flat out from the first instant
E = ecuParams(getfield_or(getfield_or(car, 'powertrain', struct()), 'control', []));
ecu = ecuInit(E, M, dt);
if E.launch && V0 < 2, thrLim = 1; end

nLogMax = ceil(tEnd / logDt) + 2;
L = struct();
fld1 = {'t', 'X', 'Y', 'psi', 'u', 'v', 'r', 'beta_deg', 'phi_deg', 'theta_deg', 'z', 'delta_deg', 'e_lat', 's', ...
        'gear', 'throttle', 'brake', 'rpm', 'ax', 'ay', 'V', 'Vt', 'thrLim', 'brkLim', 'tcCut', 'tcSlip'};
for k = 1:numel(fld1), L.(fld1{k}) = nan(1, nLogMax); end
fld4 = {'alpha_deg', 'kappa', 'camber_deg', 'travel_mm', 'Fx', 'Fy', 'Fz', 'toe_deg', 'Fsusp', 'tyreT_C', 'FzLink', 'zu'};   % FzLink / zu: 4 Nov 2026 (36-state unsprung model, kerb strikes)
for k = 1:numel(fld4), L.(fld4{k}) = nan(4, nLogMax); end
nLog = 0; tLog = -Inf; t = 0; spun = false; stopped = false;

while t < tEnd - 1e-9
    u = x(4);
    % ---- steering ----
    if openLoop
        dCmd = steerFcn(t);
    else
        [idx, sC, eLat, hdg] = pathProgress(x(1), x(2), idx, xT, yT, hT, sT, Ltr, false);
        Lp = min(max(0.25 * u, 1.5), 8);
        kap = refAt(sC + Lp, sT, kT, Ltr, false);
        dFF = atan(M.L * kap);
        psiE = hdg - x(3); psiE = atan2(sin(psiE), cos(psiE));
        intE = max(min(intE - eLat * dt, 0.5), -0.5);
        dCmd = dFF + 1.0 * psiE - atan(1.2 * eLat / (u + 2)) + 0.15 * intE + 0.5 * atan2(x(5), max(x(4), 1));   % counter-steer: follow the velocity vector (+beta)
        aF = (aPrev(1) * FzPrev(1) + aPrev(2) * FzPrev(2)) / max(FzPrev(1) + FzPrev(2), 1);
    aFf = aFf + (aF - aFf) * dt / 0.02;                  % 20 ms filter: no step-to-step chatter at the peak
    aF = aFf;
        [dCmd, frontLimited] = driverSteerGuard(dCmd, delta, aF, alphaPk, M.maxSteer);
        wide = eLat * sign(kap) < -0.3;
    end
    dCmd = max(min(dCmd, M.maxSteer), -M.maxSteer);
    if openLoop
        dFilt = dCmd;                                     % the programme already has its own ramp
    else
        dFilt = dFilt + (dCmd - dFilt) * dt / 0.04;       % driver arm lag
    end
    dRate = max(min((dFilt - delta) / dt, M.maxSteerRate), -M.maxSteerRate);
    delta = delta + dRate * dt;
    % ---- speed: PI on the target with an acceleration feed-forward ----
    if openLoop, sQ = u * t; else, sQ = sC; end
    Vt = speedFcn(t, sQ);
    Vt2 = speedFcn(t + 0.05, sQ + 0.05 * max(u, 0.5));
    axReq = (Vt2 - Vt) / 0.05;                            % target acceleration along the path
    if ~openLoop
        % running wide of the line: a driver slows down to get back on it
        % (3 m/s per metre outside, beyond a 0.2 m dead band)
        Vt = Vt - 3 * max(0, -eLat * sign(kap) - 0.2);
    end
    ev = Vt - u;
    intV = max(min(intV + ev * dt, 3), -3);
    q = 0.5 * M.rho * u^2; Fres = q * M.CDA + M.Crr * M.m * M.g;
    rpmNow = max(u / M.R, 0) * M.ratio(gear) * 60 / (2*pi);
    Fwheel = max(lut1(M.rpmGrid0, M.rpmGridD, M.Twot, min(max(rpmNow, M.idleRpm), M.redline)) * M.ratio(gear) * M.eta / M.R, 200);
    ffT = (M.m * max(axReq, 0) + Fres) / Fwheel;
    ffB = M.m * max(-axReq, 0) / FbrkCap;
    thr = ffT + 0.35 * ev + 0.08 * intV;
    brk = ffB - 0.25 * ev;
    if ev > 0, brk = min(brk, 0); else, thr = min(thr, 0); end
    if ~openLoop
        steerSat = 0.9 * steerSat + 0.1 * double(abs(delta) > 0.95 * M.maxSteer || (frontLimited && wide) || abs(eLat) > 1.0);
        thr = thr * (1 - 0.7 * steerSat);
    end
    thr = min(max(thr, 0), 1); brk = min(max(brk, 0), 1);
    if M.driveRear, kd = kPrev(3:4); else, kd = kPrev(1:2); end
    if ~E.tc
        if max(kd) > 1.15 * kappaPk, thrLim = max(thrLim - 4 * dt, 0.05); elseif max(kd) < 0.9 * kappaPk, thrLim = min(thrLim + 2 * dt, 1); end
    else
        thrLim = min(thrLim + 2 * dt, 1);                 % TC on: the driver still feeds a standing start in, then trusts the ECU
    end
    if min(kPrev) < -1.15 * kappaPk, brkLim = max(brkLim - 4 * dt, 0.1); elseif min(kPrev) > -0.9 * kappaPk, brkLim = min(brkLim + 2 * dt, 1); end
    thr = min(thr, thrLim); brk = min(brk, brkLim);
    % ---- gear ----
    if M.driveRear, omAx = 0.5 * (x(15) + x(16)); else, omAx = 0.5 * (x(13) + x(14)); end
    rpmW = max(omAx, 0) * M.ratio(gear) * 60 / (2*pi);
    if cutTimer <= 0
        if gear < M.nGears && rpmW > 0.97 * M.redline
            gear = gear + 1; cutTimer = M.shiftTime;
        elseif gear > 1 && rpmW * M.ratio(gear - 1) / M.ratio(gear) < 0.92 * M.redline && rpmW < M.minRpm * 1.3
            gear = gear - 1; cutTimer = M.shiftTime;
        end
    end
    cut = double(cutTimer > 0); cutTimer = cutTimer - dt;
    [cutTC, ecu] = ecuTractionControl(ecu, x, gear, thr, M);
    cut = max(cut, cutTC);                                % the engine takes the larger of the shift and TC cuts
    ctrl = [delta thr brk gear cut FxPrev 0];
    [x, o] = step(x, ctrl, M, dt);
    kPrev = o.kappaSS; aPrev = o.alpha_deg; FxPrev = o.FxTot; FzPrev = o.Fz;
    t = t + dt;
    if abs(o.beta_deg) > 30, spun = true; end
    if t - tLog >= logDt - 1e-9
        nLog = nLog + 1; tLog = t;
        L.t(nLog) = t; L.X(nLog) = x(1); L.Y(nLog) = x(2); L.psi(nLog) = x(3);
        L.u(nLog) = x(4); L.v(nLog) = x(5); L.r(nLog) = x(6); L.beta_deg(nLog) = o.beta_deg;
        L.phi_deg(nLog) = rad2deg(x(8)); L.theta_deg(nLog) = rad2deg(x(9)); L.z(nLog) = x(7);
        L.delta_deg(nLog) = rad2deg(delta); L.e_lat(nLog) = eLat; L.s(nLog) = sQ;
        L.gear(nLog) = gear; L.throttle(nLog) = thr; L.brake(nLog) = brk; L.rpm(nLog) = o.rpm;
        L.ax(nLog) = o.ax; L.ay(nLog) = o.ay; L.V(nLog) = o.V; L.Vt(nLog) = Vt;
        L.thrLim(nLog) = thrLim; L.brkLim(nLog) = brkLim; L.tcCut(nLog) = cutTC; L.tcSlip(nLog) = ecu.slip;
        L.alpha_deg(:, nLog) = o.alpha_deg(:); L.kappa(:, nLog) = o.kappa(:); L.camber_deg(:, nLog) = o.camber_deg(:);
        L.travel_mm(:, nLog) = o.travel_mm(:); L.Fx(:, nLog) = o.Fx(:); L.Fy(:, nLog) = o.Fy(:); L.Fz(:, nLog) = o.Fz(:);
        L.toe_deg(:, nLog) = o.toe_deg(:); L.Fsusp(:, nLog) = o.Fsusp(:); L.tyreT_C(:, nLog) = o.tyreT_C(:);
        if isfield(o, 'FzLink'), L.FzLink(:, nLog) = o.FzLink(:); end
        if isfield(o, 'zu'), L.zu(:, nLog) = o.zu(:); end
    end
    if spun, break, end
    if ~isempty(stopWhen) && stopWhen(t, x, o, sQ), stopped = true; break, end
end
for k = 1:numel(fld1), L.(fld1{k}) = L.(fld1{k})(1:nLog); end
for k = 1:numel(fld4), L.(fld4{k}) = L.(fld4{k})(:, 1:nLog); end
% tyre utilisation (friction ellipse) from the logged loads and cambers
[L.util, L.utilFront, L.utilRear] = tyreUtilisation(L, M);
L.M = M; L.man = man; L.completed = ~spun; L.spun = spun; L.stoppedEarly = stopped;
L.rackSteerLimit_deg = rad2deg(M.maxSteerKinematic);
L.steerExceedsRack = max(abs(L.delta_deg)) > L.rackSteerLimit_deg + 1e-6;
res = L;
end

function [util, uF, uR] = tyreUtilisation(L, M)
n = numel(L.t); util = nan(4, n);
sg = M.sgn(:);
for i = 1:4
    Fz = max(L.Fz(i, :), 1);
    gS = max(min(L.camber_deg(i, :), M.tpLim(5)), M.tpLim(4));   % SAE per-wheel, clamped to the envelope
    gI = -sg(i) * gS;                                     % -> MF inclination
    [~, ~, ~, d] = tireForces(zeros(1, n), zeros(1, n), min(Fz, M.tpLim(1)), gI, M.tp, false);
    gT = ones(1, n);
    if M.thermalOn > 0.5, gT = max(1 - M.tyreKT * ((L.tyreT_C(i, :) - M.tyreTopt) / M.tyreTw).^2, 0.6); end   % cold / hot tyres have less to give
    FyPk = max(d.muy .* Fz .* gT, 1); FxPk = max(d.mux .* Fz .* gT, 1);
    util(i, :) = sqrt((L.Fx(i, :) ./ FxPk).^2 + (L.Fy(i, :) ./ FyPk).^2);
end
wF = L.Fz(1:2, :); wR = L.Fz(3:4, :);
uF = sum(util(1:2, :) .* wF, 1) ./ max(sum(wF, 1), 1);
uR = sum(util(3:4, :) .* wR, 1) ./ max(sum(wR, 1), 1);
end

function a = peakSlipAngle(tp, Fz)
al = linspace(0, 15, 301);
[~, Fy] = tireForces(al, 0, Fz, 0, tp);
[~, i] = max(Fy); a = al(i);
end

function k = peakSlipRatio(tp, Fz)
kk = linspace(0, 0.3, 301);
Fx = tireForces(0, kk, Fz, 0, tp);
[~, i] = max(Fx); k = kk(i);
end
