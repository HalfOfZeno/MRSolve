function tests = test_transient
%TEST_TRANSIENT Phase 2: the 7-DOF two-track transient model, its MEX build,
% the yaw-moment diagram and the qss/transient switch in runEvent.
tests = functiontests(localfunctions);
end

function [car, veh, ggv, tr, M] = fixture()
persistent C V G T MM
if isempty(C)
    C = carDerive(carDefault()); V = build_vehicle(C); G = build_ggv(V, 0:0.5:45); T = tracks_fsae(1, V);
    MM = transientBuildModel(C, V);
end
car = C; veh = V; ggv = G; tr = T; M = MM;
end

function testSpecTyreRunsCompiled(testCase)
% a spec car's tyre (descriptive fields included) must reach the compiled step, not fall back to MATLAB silently
assumeTrue(testCase, exist('transientStep_mex', 'file') == 3, 'run transientCompile first');
for id = {'MR002F', 'MR002G'}
    c = carDerive(buildCar(id{1})); v = build_vehicle(c); M = transientBuildModel(c, v);
    verifyTrue(testCase, transientMexOk(M), sprintf('%s: transientStep_mex rejects the model struct', id{1}));
    verifyFalse(testCase, isfield(M.tp, 'identity'), 'descriptive tyre fields stay out of the force model');
end
end

function testStaticEquilibrium(testCase)
% at rest (no aero) every corner carries its static load and nothing accelerates
[~, ~, ~, ~, M] = fixture();
x = zeros(M.nStates, 1); x(4) = 0.01; x(13:16) = x(4) / M.R;     % creeping forward, wheels rolling
[xd, o] = transientDerivs(x, [0 0 0 1 0 0 0], M);
verifyEqual(testCase, sum(o.Fz), M.m * M.g, 'RelTol', 1e-9);
verifyEqual(testCase, xd(10:12), zeros(3, 1), 'AbsTol', 1e-6);
verifyEqual(testCase, o.Fz(1), o.Fz(2), 'RelTol', 1e-9);
end

function testMexMatchesMatlab(testCase)
[~, ~, ~, ~, M] = fixture();
assumeTrue(testCase, exist('transientStep_mex', 'file') == 3, 'run transientCompile first');
rng(1);
x = zeros(M.nStates, 1); x(4) = 12; x(5) = 0.3; x(6) = 0.4; x(8) = 0.01; x(13:16) = 12 / M.R * (1 + 0.02*rand(4, 1)); x(17:20) = 500 * randn(4, 1); x(21:24) = 0.02 * randn(4, 1);
ctrl = [0.05 0.6 0.1 2 0 -200 0];
[a1, o1] = transientStep(x, ctrl, M, 0.002); [a2, o2] = transientStep_mex(x, ctrl, M, 0.002);
verifyEqual(testCase, a2, a1, 'RelTol', 1e-9, 'AbsTol', 1e-9);
verifyEqual(testCase, o2.Fz, o1.Fz, 'RelTol', 1e-9);
end

function testSteadyCorneringMatchesLoadTransfer(testCase)
% hold the car in a steady left turn: lateral load transfer sums to m*ay*h
% and the four loads sum to the weight plus downforce
[~, ~, ~, ~, M] = fixture();
V = 14; ay = 10;
x = zeros(M.nStates, 1); x(4) = V; x(6) = ay / V; x(13:16) = V / M.R;
% roll from the roll stiffness (as the MMM does) so the springs carry the elastic part
Kphi = (M.KarbF + M.KarbR) + 0.5 * (mean(M.kwF) * M.tF^2 + mean(M.kwR) * M.tR^2);
hRA = (M.hRCF(1) * M.b + M.hRCR(1) * M.a) / M.L;
x(8) = -M.ms * ay * (M.hs - hRA) / Kphi;
% heave so the springs carry the downforce, relaxed Fy = steady Fy
kw0 = lut1m(M.trvGrid0, M.trvGridD, M.kwTab, [0 0 0 0]);
for it = 1:8
    [~, o] = transientDerivs(x, [0.06 0 0 3 0 0 0], M);
    x(17:20) = o.FySS(:);
    x(7) = x(7) - (M.m * M.g + o.Fdown - sum(o.Fz)) / sum(kw0);
end
[~, o] = transientDerivs(x, [0.06 0 0 3 0 0 0], M);
verifyEqual(testCase, sum(o.Fz), M.m * M.g + o.Fdown, 'RelTol', 1e-3);
verifyGreaterThan(testCase, min(o.Fz), 0);                   % no wheel lift at 1 g
dF = (o.Fz(2) - o.Fz(1)) / 2; dR = (o.Fz(4) - o.Fz(3)) / 2;
Mroll = dF * M.tF + dR * M.tR;
% the roll moment carried by the tyres equals the lateral force times the CG height
FyTot = sum(o.Fy);
verifyEqual(testCase, Mroll, FyTot * M.h, 'RelTol', 0.15);   % quasi-static roll: springs+ARB vs geometric share
verifyGreaterThan(testCase, o.Fz(2), o.Fz(1));               % right (outer) wheels loaded in a left turn
end

function testSkidpadWithinTenPercentOfQss(testCase)
[car, veh, ggv, tr] = fixture();
res = transientLapSim(tr.skidpad, car, struct('veh', veh, 'ggv', ggv, 'log_dt', 0.02));
verifyTrue(testCase, res.completed);
verifyFalse(testCase, res.transient.summary.offTrack);
verifyLessThan(testCase, res.transient.summary.pathErrorRms_m, 0.3);
verifyGreaterThan(testCase, res.lap_time, res.qss.lap_time);          % slip-angle compatible limit is below the QSS one
verifyLessThan(testCase, res.lap_time / res.qss.lap_time, 1.10);
verifyEqual(testCase, numel(res.V), numel(tr.skidpad.s));            % same grid as lap_sim
end

function testAccelerationWithinTenPercentOfQss(testCase)
[car, veh, ggv, tr] = fixture();
res = transientLapSim(tr.accel, car, struct('veh', veh, 'ggv', ggv, 'gripCorrection', false));
verifyTrue(testCase, res.completed);
verifyLessThan(testCase, res.lap_time / res.qss.lap_time, 1.10);
verifyGreaterThan(testCase, res.top_speed / res.qss.top_speed, 0.9);
verifyGreaterThan(testCase, numel(unique(res.transient.gear)), 2);    % it shifts
end

function testYawMomentDiagramProperties(testCase)
[car, veh, ggv, ~, M] = fixture();
mmd = yawMomentDiagram(car, 14, struct('veh', veh, 'M', M, 'beta_deg', -8:2:8, 'delta_deg', -24:4:24));
verifyTrue(testCase, all(isfinite(mmd.ay_g(:))) && all(isfinite(mmd.N(:))));
% odd symmetry: (beta, delta) -> (-beta, -delta) mirrors ay and N
verifyEqual(testCase, mmd.ay_g, -rot90(mmd.ay_g, 2), 'AbsTol', 1e-5);
verifyEqual(testCase, mmd.N, -rot90(mmd.N, 2), 'AbsTol', 0.05);
[aq, ~, ~] = ggv_lookup(14, ggv);
% the trimmed (slip-angle-compatible) limit sits close to the QSS
% yaw-balanced all-tyres-at-peak limit: the two use the same tyres and
% loads but their own roll / camber models (transient: springs + bars +
% aero heave; QSS: roll gradient + roll curves), so allow a few percent
verifyLessThan(testCase, mmd.ayMaxTrim_g * 9.81, 1.05 * aq);
verifyGreaterThan(testCase, mmd.ayMaxTrim_g * 9.81, 0.85 * aq);
verifyGreaterThan(testCase, mmd.stabilityIndexAtLimit, 0);      % front-limited: the limit is a push, not a spin
verifyTrue(testCase, isfinite(mmd.understeerGradient_degPerG));
verifyGreaterThan(testCase, mmd.stabilityMoment_NmPerDeg, 0);   % statically stable at the origin
end

function testRunEventModelSwitch(testCase)
car = carDefault(); car.model = 'transient';
out = runEvent(car, 'Acceleration', struct('gripCorrection', false));
verifyEqual(testCase, out.model, 'transient');
verifyTrue(testCase, isfield(out.res, 'transient'));
verifyLessThan(testCase, out.res.lap_time / out.res.qss.lap_time, 1.10);
end

function testSteadyStateTurnIsAnEquilibrium(testCase)
% the constrained quasi-static turn leaves no heave / roll / pitch
% acceleration and its relaxed tyre forces equal their steady values
[~, ~, ~, ~, M] = fixture();
M.useMex = transientMexOk(M);
[ay, N, o, x] = steadyStateTurn(M, 14, deg2rad(1.5), deg2rad(3));
verifyTrue(testCase, all(isfinite([ay N])));
verifyEqual(testCase, [o.zdd o.phidd o.thdd], [0 0 0], 'AbsTol', 1e-4);
verifyEqual(testCase, x(17:20), o.FySS(:), 'AbsTol', 0.01);          % relaxed = steady tyre force (N)
verifyEqual(testCase, o.vd + x(4) * x(6), ay, 'AbsTol', 1e-4);
% mirror image
[ay2, N2] = steadyStateTurn(M, 14, deg2rad(-1.5), deg2rad(-3));
verifyEqual(testCase, [ay2 N2], -[ay N], 'AbsTol', 1e-3);       % solver tolerance (m/s^2, N m)
end

function testTrimSteerHoldsTheTargetAcceleration(testCase)
[~, ~, ~, ~, M] = fixture();
M.useMex = transientMexOk(M);
[d, b, info] = trimSteer(M, 14, 0.5 * 9.81);
verifyTrue(testCase, info.converged);
[ay, N] = steadyStateTurn(M, 14, b, d);
verifyEqual(testCase, ay, 0.5 * 9.81, 'AbsTol', 2e-3);
verifyEqual(testCase, N, 0, 'AbsTol', 1);
verifyGreaterThan(testCase, d, 0);                              % left turn needs left steer
end

function testStepSteerResponseIsPhysical(testCase)
[car, veh, ~, ~, M] = fixture();
M.useMex = transientMexOk(M);
ss = maneuverStepSteer(car, 15, 0.4, struct('veh', veh, 'M', M));
verifyFalse(testCase, ss.spun);
verifyGreaterThan(testCase, ss.delta_deg, 0);
verifyGreaterThan(testCase, ss.rSS_degps, 0);                  % left steer -> left yaw
verifyGreaterThan(testCase, ss.aySS_g, 0.25); verifyLessThan(testCase, ss.aySS_g, 0.55);
verifyGreaterThanOrEqual(testCase, ss.rOvershoot_pct, 0);
verifyTrue(testCase, isfinite(ss.responseTime_s) && ss.responseTime_s > 0.05 && ss.responseTime_s < 1.5);
verifyEqual(testCase, ss.res.V(end), 15, 'AbsTol', 0.5);       % speed held
verifyLessThan(testCase, ss.utilRearMax, 0.6);                 % linear range: far from the limit
% a right-hand step mirrors the left-hand one
ssR = maneuverStepSteer(car, 15, 0.4, struct('veh', veh, 'M', M, 'delta_deg', -ss.delta_deg));
verifyEqual(testCase, ssR.rSS_degps, -ss.rSS_degps, 'RelTol', 1e-6);
verifyEqual(testCase, ssR.aySS_g, -ss.aySS_g, 'RelTol', 1e-6);
end

function testSlalomAtRulesSpacing(testCase)
% D.11.1.1.e: autocross slalom cones 7.62 - 12.19 m apart; the car must
% get through a 9.14 m slalom at a moderate speed cleanly
[car, veh, ~, ~, M] = fixture();
M.useMex = transientMexOk(M);
sl = maneuverSlalom(car, 10, 9.14, struct('veh', veh, 'M', M));
verifyTrue(testCase, sl.completed); verifyFalse(testCase, sl.spun);
verifyLessThan(testCase, sl.pathErrorMax_m, 0.75);
verifyEqual(testCase, sl.slalomFreq_Hz, 10 / (2 * 9.14), 'AbsTol', 1e-12);
verifyGreaterThan(testCase, sl.yawPhaseLag_deg, 0); verifyLessThan(testCase, sl.yawPhaseLag_deg, 90);
verifyGreaterThan(testCase, sl.yawRatePeak_degps, 20);
verifyEqual(testCase, size(sl.res.cones), [8 3]);
verifyEqual(testCase, diff(sl.res.cones(:, 2))', 9.14 * ones(1, 7), 'AbsTol', 1e-9);
% faster is harder: the slalom is a stability test
sl2 = maneuverSlalom(car, 15, 9.14, struct('veh', veh, 'M', M));
verifyGreaterThan(testCase, sl2.utilRearMax, sl.utilRearMax);
verifyGreaterThan(testCase, sl2.betaPeak_deg, sl.betaPeak_deg);
end

function testTrailBrakeEntryOverlapsBrakingAndCornering(testCase)
[car, veh, ggv, ~, M] = fixture();
M.useMex = transientMexOk(M);
tb = maneuverTrailBrake(car, 12, struct('veh', veh, 'M', M, 'ggv', ggv));
verifyGreaterThan(testCase, tb.overlapDist_m, 2);                  % it does trail-brake
verifyGreaterThan(testCase, tb.Ventry_mps, tb.Vc_mps + 3);         % it did brake for the corner
verifyLessThan(testCase, tb.axPeak_g, -1.0);
verifyGreaterThan(testCase, tb.ayPeak_g, 1.0);
verifyTrue(testCase, all(isfinite([tb.rSS_degps tb.rPeak_degps tb.rOvershoot_pct tb.betaPeak_deg tb.FzRearInnerMin_N tb.utilRearMax])));
verifyTrue(testCase, ischar(tb.verdict) && ~isempty(tb.verdict));
% braking much later than the friction-limited profile must be worse
tb2 = maneuverTrailBrake(car, 12, struct('veh', veh, 'M', M, 'ggv', ggv, 'lateBrake_m', 6));
verifyGreaterThan(testCase, tb2.betaPeak_deg, tb.betaPeak_deg);
end

function testStabilitySuiteSummary(testCase)
[car, veh, ggv, ~, M] = fixture();
M.useMex = transientMexOk(M);
S = stabilitySuite(car, struct('veh', veh, 'M', M, 'ggv', ggv, 'quick', true, 'mmmSpeeds', [12 16]));
verifyEqual(testCase, numel(S.mmm), 2);
verifyTrue(testCase, istable(S.summary) && height(S.summary) > 10);
verifyTrue(testCase, all(isfinite(S.summary.Value) | isnan(S.summary.Value)));
verifyTrue(testCase, iscellstr(S.findings) && ~isempty(S.findings));
end
