function tests = test_traction_control
%TEST_TRACTION_CONTROL Ignition-cut traction / launch control (8 Nov 2026):
% parameters and their validation, the ECU latency and cut granularity, TC
% reducing wheel slip on the 7-DOF launch, and the QSS utilisation model.
% DESIGN.md sec 2.
tests = functiontests(localfunctions);
end

function testParamsDefaultsAndErrors(testCase)
E0 = ecuParams();
verifyFalse(testCase, E0.tc); verifyFalse(testCase, E0.launch);          % no control struct: the old driver-only car
E = ecuParams(struct());
verifyTrue(testCase, E.tc); verifyTrue(testCase, E.launch);
verifyEqual(testCase, E.slipTarget, 0.10);
verifyError(testCase, @() ecuParams(struct('slipTarget', 0.6)), 'ecuParams:slipTarget');
verifyError(testCase, @() ecuParams(struct('tcGain', 3)), 'ecuParams:unknownField');
verifyError(testCase, @() ecuParams(struct('kp', 5)), 'ecuParams:gains');
end

function testOffMeansNoCut(testCase)
M = model();
S = ecuInit(ecuParams(struct('tc', false)), M, 0.002);
x = spinningState(M, 0.5);
[cut, S2] = ecuTractionControl(S, x, 2, 1, M);
verifyEqual(testCase, cut, 0); verifyEqual(testCase, S2, S);
end

function testLatencyAndGranularity(testCase)
% a wheel spinning far above target: the cut request saturates, but the engine only sees it after the ECU delay plus
% one firing interval, and every request is a multiple of 1/cutLevels
M = model(); dt = 0.002;
E = ecuParams(struct('tc', true, 'launch', false, 'ecuDelay_s', 0.006, 'ecuPeriod_s', 0.002, 'cutLevels', 8, 'kp', 20, 'ki', 0));
S = ecuInit(E, M, dt);
x = spinningState(M, 0.5);
cuts = zeros(1, 30); req = zeros(1, 30);
for k = 1:30
    [cuts(k), S] = ecuTractionControl(S, x, 2, 1, M);
    req(k) = S.fCmd;
end
verifyEqual(testCase, req * 8, round(req * 8), 'AbsTol', 1e-12);          % quantised to 1/8
rpm = x(15) * M.ratio(2) * 60 / (2 * pi);
delaySteps = round((0.006 + 30 / rpm) / dt);
verifyEqual(testCase, cuts(1:delaySteps), zeros(1, delaySteps), 'AbsTol', 1e-12);   % nothing before the latency
verifyGreaterThan(testCase, cuts(end), 0.5 * E.cutMax);                     % then the pattern average builds
end

function testTcReducesSlipOnLaunch(testCase)
car = carDefault(); veh = build_vehicle(car);
c = car; c.powertrain.control = struct('tc', false, 'launch', true);          % flat out, no slip control
o0 = maneuverLaunch(c, struct('veh', veh, 'useMex', false));
c.powertrain.control = struct('tc', true, 'launch', true);
o1 = maneuverLaunch(c, struct('veh', veh, 'useMex', false));
verifyLessThan(testCase, o1.meanDrivenSlip, o0.meanDrivenSlip);
verifyLessThan(testCase, o1.peakDrivenSlip, o0.peakDrivenSlip);
verifyGreaterThan(testCase, o1.tcCutMean, 0);
verifyTrue(testCase, isfinite(o1.time_s) && o1.time_s > 3 && o1.time_s < 6);   % a plausible CV 75 m
end

function testQssUtilisation(testCase)
car = carDefault();
car.powertrain.control = struct('tc', true, 'launch', true);
veh = build_vehicle(car);
V = [3 8 15 25];
u = tcQssUtil(veh, V);
verifyTrue(testCase, all(u > 0 & u <= 1));
% ideal ECU (no delay, continuous cut): the tyre sits at the target slip
c2 = car; c2.powertrain.control = struct('tc', true, 'ecuDelay_s', 0, 'ecuPeriod_s', 1e-6, 'wheelSpeedFilter_s', 1e-6, 'cutLevels', 0);
v2 = build_vehicle(c2); [uI, dI] = tcQssUtil(v2, 25);
sh = lsdSlipShape(veh.tire);
gT = interp1(sh.u, sh.g, 0.10 / sh.kappaPeak);
verifyLessThan(testCase, abs(uI - gT), 0.02 + 0.5 * dI.dKappa / sh.kappaPeak);   % only the tyre's own lag remains
% with the target AT the tyre's peak, more latency can only cost force
kp = round(sh.kappaPeak * 1000) / 1000;
c3 = car; c3.powertrain.control = struct('tc', true, 'launch', true, 'slipTarget', kp);
c4 = car; c4.powertrain.control = struct('tc', true, 'launch', true, 'slipTarget', kp, 'ecuDelay_s', 0.03);
uF = tcQssUtil(build_vehicle(c3), V); uS = tcQssUtil(build_vehicle(c4), V);
verifyLessThanOrEqual(testCase, uS, uF + 1e-9);
verifyLessThan(testCase, uS(1), uS(end));                                  % low speed + excess torque: the worst case
% tractionUtil routes to it (model 'physics' default) and keeps the constants on request
verifyEqual(testCase, tractionUtil(veh, V), u, 'AbsTol', 1e-12);
c5 = car; c5.powertrain.control = struct('tc', true, 'launch', true, 'model', 'constant');
verifyEqual(testCase, tractionUtil(build_vehicle(c5), 15), 0.97, 'AbsTol', 1e-12);
end

function M = model()
persistent Mc
if isempty(Mc), car = carDefault(); Mc = transientBuildModel(car, build_vehicle(car)); end
M = Mc;
end

function x = spinningState(M, slip)
x = zeros(M.nStates, 1); x(4) = 10; x(13:16) = 10 / M.R; x(15:16) = (1 + slip) * 10 / M.R; x(25:28) = 60;
end
