function tests = test_transient_thermal
%TEST_TRANSIENT_THERMAL Phase 3 (4 Oct 2026): the tyre thermal model
% (car.tires.thermal, four bulk-temperature states) and the elastokinematic
% compliance hook (hp.compliance.toePerFy / camberPerFy) of the transient
% model. Both are OFF / zero by default and must then leave every result
% exactly as before.
tests = functiontests(localfunctions);
end

function [car, veh, M] = fixture()
persistent C V MM
if isempty(C)
    C = carDerive(carDefault()); V = build_vehicle(C); MM = transientBuildModel(C, V); MM.useMex = transientMexOk(MM);
end
car = C; veh = V; M = MM;
end

function x = corneringState(M)
% a mid-corner state: 14 m/s, 3 deg of front steer, 1 deg sideslip, rolling wheels
x = zeros(M.nStates, 1); x(4) = 14; x(5) = -0.25; x(6) = 0.5; x(13:16) = 14 / M.R;
end

function testDefaultsAreOffAndInert(testCase)
% thermal off: the temperature states do nothing (grip 1, no heating) and
% the model has the 28 named states
[car, ~, M] = fixture();
verifyFalse(testCase, car.tires.thermal.enabled);
verifyEqual(testCase, M.thermalOn, 0);
verifyEqual(testCase, M.nStates, 28);
verifyEqual(testCase, numel(transientStateNames()), 28);
x = corneringState(M); x(25:28) = [25 75 120 200];                % wild temperatures must be ignored
[xd, o] = transientDerivs(x, [deg2rad(3) 0 0 3 0 0 0], M);
verifyEqual(testCase, o.gripT, [1 1 1 1]);
verifyEqual(testCase, xd(25:28), zeros(4, 1));
verifyEqual(testCase, M.compToeFy, zeros(1, 4)); verifyEqual(testCase, M.compCamFy, zeros(1, 4));
end

function testWarmTyresMatchThermalOff(testCase)
% at the optimum temperature the thermal model must be invisible
[car, veh, M] = fixture();
c2 = car; c2.tires.thermal.enabled = true;
M2 = transientBuildModel(c2, veh);
x = corneringState(M); x(25:28) = M2.tyreTopt;
ctrl = [deg2rad(3) 0.3 0 3 0 0 0];
[xd1, o1] = transientDerivs(x, ctrl, M);
[xd2, o2] = transientDerivs(x, ctrl, M2);
verifyEqual(testCase, o2.gripT, [1 1 1 1], 'AbsTol', 1e-12);
verifyEqual(testCase, xd2(1:24), xd1(1:24), 'AbsTol', 1e-9);
verifyEqual(testCase, o2.FySS, o1.FySS, 'AbsTol', 1e-9);
verifyTrue(testCase, all(isfinite(xd2(25:28))));
end

function testColdTyresHaveLessGripAndHeatUp(testCase)
% cold start (25 C, 50 C below the optimum): grip multiplier 1 - 0.2*(50/40)^2
% = 0.6875, every tyre force scales by it, and the temperature rises
[car, veh, M] = fixture();
c2 = car; c2.tires.thermal.enabled = true;
M2 = transientBuildModel(c2, veh);
x = corneringState(M); x(25:28) = 25;
ctrl = [deg2rad(3) 0.3 0 3 0 0 0];
[xdW, oW] = transientDerivs(x, ctrl, M);
[xdC, oC] = transientDerivs(x, ctrl, M2);
gExp = 1 - 0.2 * ((25 - 75) / 40)^2;
verifyEqual(testCase, oC.gripT, gExp * [1 1 1 1], 'AbsTol', 1e-12);
verifyEqual(testCase, oC.FySS, oW.FySS * gExp, 'RelTol', 1e-9);   % instantaneous tyre force scales
verifyEqual(testCase, xdC(17:20), xdW(17:20) * gExp, 'RelTol', 1e-9);   % ...and so does the relaxation drive (FyLag = 0 here)
% heating = |Fx Vsx| + |Fy Vsy| + Crr Fz Vx with the RELAXED lateral force: a
% cornering tyre heats more than a free-rolling one at the same slip
xL = x; xL(17:20) = [900 1400 800 1300]; [xdL, ~] = transientDerivs(xL, ctrl, M2);
verifyGreaterThan(testCase, min(xdL(25:28) - xdC(25:28)), 1e-6);
verifyTrue(testCase, all(xdC(25:28) > 0));                         % heating from slip power, no cooling at ambient
% the grip bell is floored at 0.6 (a stone-cold or overheated tyre still grips)
x(25:28) = 200; [~, oH] = transientDerivs(x, ctrl, M2);
verifyEqual(testCase, oH.gripT, 0.6 * [1 1 1 1], 'AbsTol', 1e-12);
verifyTrue(testCase, all(oH.tyreT_C == 200));
end

function testThermalLapStartsColdAndWarmsUp(testCase)
% a short standing-start run on cold tyres: the temperatures rise
% monotonically from the initial value and the run is slower than on warm
% tyres; with thermal off the logged temperatures stay at the initial value
[car, veh, ~] = fixture();
c2 = car; c2.tires.thermal.enabled = true;
veh2 = veh; veh2.car = c2; M2 = transientBuildModel(c2, veh2); M2.useMex = transientMexOk(M2);
man = struct('name', 'launch', 'V0', 2, 'tEnd', 2.5, 'path', straightPath(), 'speedFcn', @(t, s) 30, 'tyreT0_C', 25);
o2 = struct('veh', veh2, 'M', M2, 'log_dt', 0.01);
rc = maneuverSim(c2, man, o2);
verifyEqual(testCase, rc.tyreT_C(:, 1), 25 * ones(4, 1), 'AbsTol', 0.5);
verifyGreaterThan(testCase, max(rc.tyreT_C(:, end)), 26);          % the driven tyres warmed up
verifyTrue(testCase, all(diff(max(rc.tyreT_C, [], 1)) >= -1e-6));
manW = man; manW.tyreT0_C = M2.tyreTopt;
rw = maneuverSim(c2, manW, o2);
verifyGreaterThan(testCase, rw.V(end), rc.V(end) + 0.3);           % warm tyres accelerate harder
end

function testRearComplianceShiftsUndersteer(testCase)
% rear toe compliance: toePerFy > 0 toes the loaded (outside) rear wheel in
% under cornering load -> the rear steers into the turn -> more understeer
% (larger steer per g); the opposite sign gives less. The front moves it the
% other way.
[car, veh, M] = fixture();
K0 = steerGradient(M);
cP = car; cP.geometry.hpRear.compliance.toePerFy = 5e-4; MP = transientBuildModel(cP, veh); MP.useMex = transientMexOk(MP);
cN = car; cN.geometry.hpRear.compliance.toePerFy = -5e-4; MN = transientBuildModel(cN, veh); MN.useMex = transientMexOk(MN);
KP = steerGradient(MP); KN = steerGradient(MN);
verifyGreaterThan(testCase, KP, K0 + 0.2);
verifyLessThan(testCase, KN, K0 - 0.2);
cF = car; cF.geometry.hpFront.compliance.toePerFy = 5e-4; MF = transientBuildModel(cF, veh); MF.useMex = transientMexOk(MF);
verifyLessThan(testCase, steerGradient(MF), K0 - 0.2);             % front toe-in under load steers the front MORE into the turn
end

function testCamberComplianceChangesCamberOnly(testCase)
% camber compliance must change the camber the tyre sees (SAE per-wheel
% sign) by compCamFy * outboard force and nothing else at zero lateral force
[car, veh, M] = fixture();
c2 = car; c2.geometry.hpFront.compliance.camberPerFy = 1e-3; M2 = transientBuildModel(c2, veh);
x = corneringState(M); x(17:20) = [1000 1500 900 1400];           % relaxed forces (left positive)
ctrl = [deg2rad(3) 0 0 3 0 0 0];
[~, o1] = transientDerivs(x, ctrl, M); [~, o2] = transientDerivs(x, ctrl, M2);
dCam = o2.camber_deg - o1.camber_deg;
verifyEqual(testCase, dCam(1:2), 1e-3 * [1000, -1500], 'AbsTol', 1e-9);   % FL outboard = +Fy, FR outboard = -Fy
verifyEqual(testCase, dCam(3:4), [0 0], 'AbsTol', 1e-12);
verifyEqual(testCase, o2.toe_deg, o1.toe_deg, 'AbsTol', 1e-12);
end

function K = steerGradient(M)
% steer gradient from two trimmed steady turns at 15 m/s: d(delta)/d(ay) in deg/g
V = 15; g = 9.81;
d1 = trimSteer(M, V, 0.4 * g); d2 = trimSteer(M, V, 0.8 * g);
K = rad2deg(d2 - d1) / 0.4;
end

function p = straightPath()
x = 0:0.5:120; p = struct('x', x, 'y', zeros(size(x)), 'heading', zeros(size(x)), 'kappa', zeros(size(x)), 's', x, 'length', 120, 'closed', false);
end
