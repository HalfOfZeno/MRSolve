function res = transientLapSim(track, car, opts)
%TRANSIENTLAPSIM Time-domain lap on the 7-DOF two-track model with a
% preview driver following the track centreline and the QSS speed profile.
%
%   res = transientLapSim(track, car)
%   res = transientLapSim(track, car, opts)
%     opts.veh, opts.ggv, opts.qss  reuse a built vehicle / envelope / QSS
%                                   lap_sim result on the same track
%     opts.dt          integration step [s] (default 0.002, RK4)
%     opts.speedMargin target speed = margin * QSS speed (default 0.985)
%     opts.log_dt      logging interval [s] (default 0.01)
%     opts.progress    progress(frac, msg)
%     opts.maxTimeFactor  abort after factor * QSS lap time (default 2.5)
%     opts.maxSteer_deg  driver steer limit (default max(kinematic rack limit, 20))
%     opts.useMex      use transientStep_mex when available (default true; see transientCompile.m)
%   car.driver (24 Oct 2026, car/carDefault.m; every field optional, the
%   defaults are the values that were hard-coded here before):
%     .previewTime_s     steering preview = previewTime * speed, clamped to
%                        1.5-8 m (default 0.25 s)
%     .reactionDelay_s   first-order lag of the driver's arm on the steer
%                        command (default 0.04 s)
%     .steerRateMax_degps HANDWHEEL rate limit, deg/s (default 1000); applied
%                        at the road wheel through the overall steering ratio
%                        (rack travel / mm-per-turn over the driver's lock)
%                        and never above the model's own 600 deg/s road-wheel
%                        limit (transientBuildModel.m)
%     .skill             fraction of the GGV envelope the driver uses; acts on
%                        the QSS target speeds through build_ggv (the physical
%                        tyre limits of the 7-DOF model are untouched)
%
%   res : the same fields as lap_sim.m's result on the TRACK grid (s, V, t,
%         lat_g, long_g, ax, throttle, brake, rpm, gear, Fz_FL..RR, lap_time,
%         top_speed, length, timing) so every plot works unchanged, plus
%         res.transient with the full time histories (t, X, Y, psi, u, v, r,
%         beta_deg, phi_deg, theta_deg, z, delta_deg, alpha_deg(4), kappa(4),
%         camber_deg(4), travel_mm(4), Fx, Fy, Fz (4 each), e_lat, gear,
%         throttle, brake, rpm, FzLink (4 x n: the force the suspension puts
%         on each wheel = on the chassis, N) and zu (4 x n unsprung heave, m;
%         zeros on the 28-state model) - as maneuverSim.m logs them, for
%         viz/app/vizWheelHop.m) and res.transient.summary (max yaw rate,
%         max sideslip, max roll, max pitch, off-track flag, path error rms).
%
% Driver model: pure-pursuit steering on a speed-scaled preview distance
% plus a lateral-error correction; throttle / brake from a proportional
% speed controller on the look-ahead target speed with the QSS pedal
% utilisation as feed-forward; simple slip-ratio traction / lock control;
% the gear follows the QSS best-gear-at-speed rule with a torque cut per
% shift. It is deliberately simple and repeatable - a benchmark driver, not
% a human. A lap that the driver cannot hold (off-track) is reported, not
% hidden (res.transient.summary.offTrack).
if nargin < 3 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
dt = getfield_or(opts, 'dt', 0.002);
logDt = getfield_or(opts, 'log_dt', 0.01);
margin = getfield_or(opts, 'speedMargin', 0.985);
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
if isempty(car), car = veh.car; end                 % the car argument wins (2026-10-05 review: a thermal / compliance / damper edit on car was dropped when opts.veh was passed)
ggv = getfield_or(opts, 'ggv', []); if isempty(ggv), ggv = build_ggv(veh, car.sim.V_grid_mps); end
qss = getfield_or(opts, 'qss', []); if isempty(qss), qss = lap_sim(track, veh, ggv, car.sim.n_loops); end
M = transientBuildModel(car, veh);
% The QSS envelope assumes every tyre at its own peak with only yaw-moment
% balance; the real car is limited by slip-angle compatibility (front or rear
% saturates first). Correct the target speed in corners by the ratio of the
% trimmed MMM limit to the QSS limit at a few speeds (opts.gripCorrection).
if isfield(opts, 'maxSteer_deg') && ~isempty(opts.maxSteer_deg), M.maxSteer = deg2rad(opts.maxSteer_deg); end
% ---- driver model parameters (car.driver; defaults = the former hard-coded values)
drv = getfield_or(car, 'driver', struct());
prevT = getfield_or(drv, 'previewTime_s', 0.25);
reactT = max(getfield_or(drv, 'reactionDelay_s', 0.04), dt);
hwRate = getfield_or(drv, 'steerRateMax_degps', Inf);
if isfinite(hwRate) && hwRate > 0
    st = getfield_or(car, 'steering', struct());
    hwLockToLock = getfield_or(st, 'rackTravel_mm', 105.5) / getfield_or(st, 'rackMmPerTurn', 87.88) * 360;   % handwheel deg
    ratioOverall = hwLockToLock / max(2 * rad2deg(M.maxSteer), 1);                                            % handwheel deg per road-wheel deg at the driver's lock
    M.maxSteerRate = min(M.maxSteerRate, deg2rad(hwRate / ratioOverall));
end
M.useMex = getfield_or(opts, 'useMex', true) && transientMexOk(M);
gripCorr = getfield_or(opts, 'gripCorrection', true);
if gripCorr
    Vs = [10 14 18 25];
    fCorr = ones(size(Vs));
    for k = 1:numel(Vs)
        mm = yawMomentDiagram(car, Vs(k), struct('veh', veh, 'beta_deg', -10:2:10, 'delta_deg', -40:4:40, 'M', M));
        [aq, ~, ~] = ggv_lookup(Vs(k), ggv);
        fCorr(k) = min(max(mm.ayMaxTrim_g * 9.81 / max(aq, 1), 0.85), 1.05);
    end
else
    Vs = [10 25]; fCorr = [1 1];
end
if M.useMex, step = @transientStep_mex; else, step = @transientStep; end
if M.useMex, solverName = 'MEX'; else, solverName = 'MATLAB'; end
prog(0.05, ['Transient model built (' solverName ')']);

% ---- reference profile on the track grid ----
sT = track.s(:)'; N = numel(sT); Ltr = track.length;
xT = track.x(:)'; yT = track.y(:)'; hT = track.heading(:)'; kT = track.kappa(:)';
Vref = qss.V(:)' * margin;
% scale the QSS speed where it is cornering-limited: V ~ sqrt(ay) -> factor sqrt(fCorr)
latFrac = min(abs(qss.lat_g(:)') * 9.81 ./ max(interp1(ggv.V, ggv.ay_max, qss.V(:)', 'linear', 'extrap'), 1), 1);
fV = interp1(Vs, fCorr, min(max(qss.V(:)', Vs(1)), Vs(end)), 'linear');
Vref = Vref .* (1 - latFrac + latFrac .* sqrt(max(fV, 0.5)));
thrRef = qss.throttle(:)'; brkRef = qss.brake(:)';
dsMean = mean(diff(sT));
closed = track.closed;
% the QSS brake trace is a utilisation of the TYRE budget; the pedal command
% here scales the hardware capacity, which exceeds the tyres by the lock
% margin (T.3.1.2.c) - scale the feed-forward so 1.0 in QSS ~ tyre limit
if isfield(ggv, 'brake_lock_margin'), brakeScale = 1 / (1 + max(ggv.brake_lock_margin)); else, brakeScale = 0.6; end

% ---- initial state ----
x = zeros(M.nStates, 1);
if closed, u0 = max(Vref(1), 1); else, u0 = 0.3; end
x(1) = xT(1); x(2) = yT(1); x(3) = hT(1); x(4) = u0;
x(6) = u0 * kT(1);                                        % yaw rate consistent with the path at the start
Wsp = M.Ws; x(7) = 0;                                    %#ok<NASGU> ride height = static
x(13:16) = u0 / M.R;
x(25:28) = M.tyreT0;                                      % tyre temperatures (cold start when the thermal model is on)
% static loads for the tyre lateral state start at zero force
gear = max(1, lut1(M.vGrid0, M.vGridD, M.gearLUT, u0)); gear = round(gear);
delta = atan(M.L * kT(1)); dFilt = delta; cutTimer = 0; thr = 0; brk = 0;
intV = 0;

tMax = getfield_or(opts, 'maxTimeFactor', 2.5) * qss.lap_time + 5;
nLogMax = ceil(tMax / logDt) + 2;
L = struct();
fld1 = {'t', 'X', 'Y', 'psi', 'u', 'v', 'r', 'beta_deg', 'phi_deg', 'theta_deg', 'z', 'delta_deg', 'e_lat', 's', ...
        'gear', 'throttle', 'brake', 'rpm', 'ax', 'ay', 'V', 'thrLim', 'brkLim', 'steerSat', 'Vt', 'tcCut', 'tcSlip'};
for k = 1:numel(fld1), L.(fld1{k}) = nan(1, nLogMax); end
fld4 = {'alpha_deg', 'kappa', 'camber_deg', 'travel_mm', 'Fx', 'Fy', 'Fz', 'toe_deg', 'tyreT_C', 'FzLink', 'zu'};   % FzLink / zu: 4 Nov 2026 (36-state unsprung model, as maneuverSim.m)
for k = 1:numel(fld4), L.(fld4{k}) = nan(4, nLogMax); end
nLog = 0; tLog = -Inf;

idx = 1; sC = 0; lapDone = false; t = 0; tTimingStart = NaN; offTrack = false; eLatHist = [];
timingStart = 0; if ~closed && isfield(track, 'timing_start_s') && ~isempty(track.timing_start_s), timingStart = track.timing_start_s; end
nSteps = 0; lastProg = 0; kPrev = zeros(1, 4); idxPrev = 1; FxPrev = 0; intE = 0; steerSat = 0; thrLim = 1; brkLim = 1; aPrev = zeros(1, 4); FzPrev = M.Ws + M.Wu; aFf = 0;
if ~closed, thrLim = 0.6; end                            % standing start: the driver feeds the throttle in rather than dumping it
% ECU traction / launch control (8 Nov 2026, powertrain/control/): with TC on the driver trusts it (no driver slip
% limiter on the driven wheels); with launch control a standing start is flat out from the first instant
E = ecuParams(getfield_or(getfield_or(car, 'powertrain', struct()), 'control', []));
ecu = ecuInit(E, M, dt);
if E.launch && ~closed, thrLim = 1; end
% front peak slip angle of the tyre model at a typical corner load (deg)
alphaPk = peakSlipAngle(M.tp, 0.5 * (M.Ws(1) + M.Wu(1)) * 1.6) + 0.5;
kappaPk = peakSlipRatio(M.tp, (M.Ws(3) + M.Wu(3)) * 1.3);       % rear tyre's peak slip ratio under squat
halfWidth = Inf; if isfield(track, 'width') && ~isempty(track.width), halfWidth = track.width / 2; end

while ~lapDone && t < tMax
    % ---- where are we on the path ----
    [idx, sC, eLat, hdg] = pathProgress(x(1), x(2), idx, xT, yT, hT, sT, Ltr, closed);
    if abs(eLat) > halfWidth + 1.0, offTrack = true; end
    u = x(4);
    % ---- driver: steering = curvature feed-forward at a short preview
    % + heading error + Stanley cross-track term + integral + counter-steer ----
    Lp = min(max(prevT * u, 1.5), 8);
    kap = refAt(sC + Lp, sT, kT, Ltr, closed);
    dFF = atan(M.L * kap);
    psiE = hdg - x(3); psiE = atan2(sin(psiE), cos(psiE));
    intE = max(min(intE - eLat * dt, 0.5), -0.5);
    dCmd = dFF + 1.0 * psiE - atan(1.2 * eLat / (u + 2)) + 0.15 * intE + 0.5 * atan2(x(5), max(x(4), 1));   % counter-steer: follow the velocity vector (+beta)
    % slip-angle awareness: the steer is held inside the band that keeps the
    % (load-weighted) front slip angle at or below the tyre's peak
    aF = (aPrev(1) * FzPrev(1) + aPrev(2) * FzPrev(2)) / max(FzPrev(1) + FzPrev(2), 1);
    aFf = aFf + (aF - aFf) * dt / 0.02;                  % 20 ms filter: no step-to-step chatter at the peak
    aF = aFf;
    [dCmd, frontLimited] = driverSteerGuard(dCmd, delta, aF, alphaPk, M.maxSteer);
    % driver arm: first-order lag (40 ms) plus a rate limit - removes the
    % step-to-step chatter a raw feedback law would put into the tyres
    dFilt = dFilt + (dCmd - dFilt) * dt / reactT;
    dRate = max(min((dFilt - delta) / dt, M.maxSteerRate), -M.maxSteerRate);
    delta = delta + dRate * dt;
    % ---- driver: speed ----
    Lv = min(max(0.12 * u, 1), 4);
    Vt = refAt(sC + Lv, sT, Vref, Ltr, closed);
    % running wide of the line: a driver slows down to get back on it
    % (3 m/s per metre outside, beyond a 0.2 m dead band)
    Vt = Vt - 3 * max(0, -eLat * sign(kap) - 0.2);
    ff_t = refAt(sC, sT, thrRef, Ltr, closed); ff_b = refAt(sC, sT, brkRef, Ltr, closed) * brakeScale;
    ev = Vt - u;
    intV = max(min(intV + ev * dt, 2), -2);
    thr = ff_t + 0.35 * ev + 0.05 * intV;
    brk = ff_b - 0.25 * brakeScale * ev;
    if ev > 0, brk = min(brk, 0.0); else, thr = min(thr, 0.0); end
    % steer saturation / front tyres at their peak while running wide: the
    % driver lifts (understeer-limited)
    wide = eLat * sign(kap) < -0.3;
    steerSat = 0.9 * steerSat + 0.1 * double(abs(delta) > 0.95 * M.maxSteer || (frontLimited && wide) || abs(eLat) > 1.0);
    thr = thr * (1 - 0.7 * steerSat);
    thr = min(max(thr, 0), 1); brk = min(max(brk, 0), 1);
    % traction / lock control: persistent limiters driven by the slip ratios
    if M.driveRear, kd = kPrev(3:4); else, kd = kPrev(1:2); end
    if ~E.tc
        if max(kd) > 1.15 * kappaPk, thrLim = max(thrLim - 4 * dt, 0.05); elseif max(kd) < 0.9 * kappaPk, thrLim = min(thrLim + 2 * dt, 1); end
    else
        thrLim = min(thrLim + 2 * dt, 1);                 % TC on: the driver still feeds a standing start in, then trusts the ECU
    end
    if min(kPrev) < -1.15 * kappaPk, brkLim = max(brkLim - 4 * dt, 0.1); elseif min(kPrev) > -0.9 * kappaPk, brkLim = min(brkLim + 2 * dt, 1); end
    % oversteer reflex: lift when the sideslip grows
    betaNow = atan2(x(5), max(x(4), 1));
    if abs(betaNow) > deg2rad(5), thrLim = max(thrLim - 4 * dt, 0.05); end
    thr = min(thr, thrLim); brk = min(brk, brkLim);
    % ---- gear: rpm-based with hysteresis (upshift near the redline, downshift
    % only when the lower gear would still sit below 92 % of the redline) ----
    if M.driveRear, omAx = 0.5 * (x(15) + x(16)); else, omAx = 0.5 * (x(13) + x(14)); end
    rpmNow = max(omAx, 0) * M.ratio(gear) * 60 / (2*pi);
    if cutTimer <= 0
        if gear < M.nGears && rpmNow > 0.97 * M.redline
            gear = gear + 1; cutTimer = M.shiftTime;
        elseif gear > 1 && rpmNow * M.ratio(gear - 1) / M.ratio(gear) < 0.92 * M.redline && rpmNow < M.minRpm * 1.3
            gear = gear - 1; cutTimer = M.shiftTime;
        end
    end
    cut = double(cutTimer > 0); cutTimer = cutTimer - dt;
    [cutTC, ecu] = ecuTractionControl(ecu, x, gear, thr, M);
    cut = max(cut, cutTC);                                % the engine takes the larger of the shift and TC cuts
    ctrl = [delta thr brk gear cut FxPrev 0];
    % ---- RK4 ----
    [x, o] = step(x, ctrl, M, dt);
    kPrev = o.kappaSS; aPrev = o.alpha_deg; FxPrev = o.FxTot; FzPrev = o.Fz;
    t = t + dt; nSteps = nSteps + 1;
    % ---- logging ----
    if t - tLog >= logDt - 1e-9
        nLog = nLog + 1; tLog = t;
        L.t(nLog) = t; L.X(nLog) = x(1); L.Y(nLog) = x(2); L.psi(nLog) = x(3);
        L.u(nLog) = x(4); L.v(nLog) = x(5); L.r(nLog) = x(6); L.beta_deg(nLog) = o.beta_deg;
        L.phi_deg(nLog) = rad2deg(x(8)); L.theta_deg(nLog) = rad2deg(x(9)); L.z(nLog) = x(7);
        L.delta_deg(nLog) = rad2deg(delta); L.e_lat(nLog) = eLat; L.s(nLog) = sC;
        L.gear(nLog) = gear; L.throttle(nLog) = thr; L.brake(nLog) = brk; L.rpm(nLog) = o.rpm;
        L.ax(nLog) = o.ax; L.ay(nLog) = o.ay; L.V(nLog) = o.V;
        L.thrLim(nLog) = thrLim; L.brkLim(nLog) = brkLim; L.steerSat(nLog) = steerSat; L.Vt(nLog) = Vt;
        L.tcCut(nLog) = cutTC; L.tcSlip(nLog) = ecu.slip;
        L.alpha_deg(:, nLog) = o.alpha_deg(:); L.kappa(:, nLog) = o.kappa(:); L.camber_deg(:, nLog) = o.camber_deg(:);
        L.travel_mm(:, nLog) = o.travel_mm(:); L.Fx(:, nLog) = o.Fx(:); L.Fy(:, nLog) = o.Fy(:); L.Fz(:, nLog) = o.Fz(:);
        L.toe_deg(:, nLog) = o.toe_deg(:); L.tyreT_C(:, nLog) = o.tyreT_C(:);
        if isfield(o, 'FzLink'), L.FzLink(:, nLog) = o.FzLink(:); end
        if isfield(o, 'zu'), L.zu(:, nLog) = o.zu(:); end
    end
    if isnan(tTimingStart) && timingStart > 0 && sC >= timingStart, tTimingStart = t; end
    if closed
        if idx < idxPrev - N / 2, lapDone = true; sC = Ltr; end     % passed the start/finish line
    elseif sC >= Ltr - 0.5 * dsMean
        lapDone = true;
    end
    idxPrev = idx;
    if sC / Ltr - lastProg > 0.05, lastProg = sC / Ltr; prog(0.1 + 0.85 * lastProg, sprintf('t = %.1f s, s = %.0f m', t, sC)); end
end
for k = 1:numel(fld1), L.(fld1{k}) = L.(fld1{k})(1:nLog); end
for k = 1:numel(fld4), L.(fld4{k}) = L.(fld4{k})(:, 1:nLog); end

% ---- results on the track grid (same fields as lap_sim.m) ----
sH = cummax(L.s); [sU, iu] = unique(sH);
res = struct();
res.s = sT;
onGrid = @(q) interp1(sU, q(iu), sT, 'linear', 'extrap');
res.V = onGrid(L.V); res.t = onGrid(L.t);
res.rpm = onGrid(L.rpm); res.gear = round(onGrid(L.gear));
res.ax = onGrid(L.ax); res.long_g = res.ax / 9.81; res.lat_g = onGrid(L.ay) / 9.81;
res.throttle = onGrid(L.throttle); res.brake = onGrid(L.brake);
res.Fz_FL = onGrid(L.Fz(1, :)); res.Fz_FR = onGrid(L.Fz(2, :)); res.Fz_RL = onGrid(L.Fz(3, :)); res.Fz_RR = onGrid(L.Fz(4, :));
res.Fz_front = res.Fz_FL + res.Fz_FR; res.Fz_rear = res.Fz_RL + res.Fz_RR;
res.dt = [diff(res.t) 0];
if lapDone, res.lap_time = t; else, res.lap_time = NaN; end
res.t_timing_start = 0; res.length = Ltr;
if timingStart > 0 && ~isnan(tTimingStart)
    res.t_timing_start = tTimingStart; res.lap_time = res.lap_time - tTimingStart;
    res.timing_start_s = timingStart; res.length = Ltr - timingStart;
end
res.top_speed = max(L.V);
res.model = 'transient';
res.completed = lapDone;
summ = struct('usedMex', M.useMex, 'maxYawRate_degps', rad2deg(max(abs(L.r))), 'maxSideslip_deg', max(abs(L.beta_deg)), ...
    'maxRoll_deg', max(abs(L.phi_deg)), 'maxPitch_deg', max(abs(L.theta_deg)), 'offTrack', offTrack, ...
    'pathErrorRms_m', sqrt(mean(L.e_lat.^2)), 'maxPathError_m', max(abs(L.e_lat)), ...
    'maxSteer_deg', max(abs(L.delta_deg)), 'steerExceedsRack', max(abs(L.delta_deg)) > rad2deg(M.maxSteerKinematic) + 1e-6, ...
    'rackSteerLimit_deg', rad2deg(M.maxSteerKinematic), 'steps', nSteps, 'dt', dt, 'qssLapTime', qss.lap_time, ...
    'speedMargin', margin, 'thermalOn', M.thermalOn > 0.5, 'tyreTopt_C', M.tyreTopt, ...
    'driverPreviewTime_s', prevT, 'driverReactionDelay_s', reactT, 'driverSteerRateMax_degps', hwRate, ...
    'driverRoadWheelRateLimit_degps', rad2deg(M.maxSteerRate), 'driverSkill', getfield_or(drv, 'skill', 1), ...
    'tyreTmax_C', max(L.tyreT_C(:)), 'tyreTend_C', L.tyreT_C(:, end).', 'tractionControl', E.tc, 'launchControl', E.launch);
L.summary = summ;
L.M = struct('thermalOn', M.thermalOn, 'tyreTopt', M.tyreTopt, 'unsprungDof', M.unsprungDof, 'roadN', M.roadN);   % the model fields the trace / wheel-hop viz need (not the whole M: keeps results small)
res.transient = L;
res.qss = qss;
prog(1, 'Done');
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
