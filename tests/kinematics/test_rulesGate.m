function tests = test_rulesGate
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testGateReflectsUnderlyingReport(testCase)
vp = vehicleParams();
hpF = frontHardpoints(); hpR = rearHardpoints();
dF = deriveCornerGeometry(hpF); dR = deriveCornerGeometry(hpR);
sweepF = runCornerSweep(hpF, dF, linspace(-25, 25, 21), 0);
sweepR = runCornerSweep(hpR, dR, linspace(-25, 25, 21), 0);
gridF = runSteerBumpGrid(hpF, dF, linspace(-25, 25, 5), linspace(-15, 15, 3));
pkgF = computePackagingClearance(hpF, gridF);

gate = checkRulesGate(vp, sweepF, sweepR, pkgF);
report = checkFSAERulesCompliance(vp, sweepF, sweepR, pkgF);
isInfo = strcmp({report.rule}, 'N/A (informational only)');
checked = report(~isInfo);
verifyEqual(testCase, gate.nChecked, numel(checked));
verifyEqual(testCase, gate.allPass, all([checked.pass]));
end

function testGateFailsWhenWheelbaseBelowMinimum(testCase)
vp = vehicleParams();
vp.wheelbase = 1500;  % below V.1.2's 1525mm minimum
hpF = frontHardpoints(); hpR = rearHardpoints();
dF = deriveCornerGeometry(hpF); dR = deriveCornerGeometry(hpR);
sweepF = runCornerSweep(hpF, dF, linspace(-25, 25, 21), 0);
sweepR = runCornerSweep(hpR, dR, linspace(-25, 25, 21), 0);
gridF = runSteerBumpGrid(hpF, dF, linspace(-25, 25, 5), linspace(-15, 15, 3));
pkgF = computePackagingClearance(hpF, gridF);

gate = checkRulesGate(vp, sweepF, sweepR, pkgF);
verifyFalse(testCase, gate.allPass);
verifyGreaterThan(testCase, gate.nFailed, 0);
verifyTrue(testCase, any(contains(gate.failReasons, 'V.1.2')));
end

function testGateChecksHardpointDerivedWheelbase(testCase)
% Since 2026-09-24 (solver code review finding S5) vp.wheelbase is derived
% from the hardpoints (config/deriveVehicleGeometry.m). The shipped
% geometry (placeholder wheel centres) gives 1520 mm < 1525 mm, so V.1.2
% must FAIL honestly - it used to PASS on a 1535 mm placeholder the
% hardpoints never had - and a +10 mm wheelbase candidate must pass it.
vp = vehicleParams();
geo = deriveVehicleGeometry();
verifyEqual(testCase, vp.wheelbase, geo.wheelbase, 'AbsTol', 1e-12);
hpF = frontHardpoints(); hpR = rearHardpoints();
dF = deriveCornerGeometry(hpF); dR = deriveCornerGeometry(hpR);
sweepF = runCornerSweep(hpF, dF, linspace(-25, 25, 21), 0);
sweepR = runCornerSweep(hpR, dR, linspace(-25, 25, 21), 0);
gridF = runSteerBumpGrid(hpF, dF, linspace(-25, 25, 5), linspace(-15, 15, 3));
pkgF = computePackagingClearance(hpF, gridF);
gate = checkRulesGate(vp, sweepF, sweepR, pkgF);
row = gate.report(strcmp({gate.report.rule}, 'V.1.2'));
verifyEqual(testCase, row.pass, geo.wheelbase >= 1525);
[~, hpR2, vp2] = makeChassisCandidate(hpF, hpR, vp, struct('wheelbaseDeltaMm', 10));
sweepR2 = runCornerSweep(hpR2, deriveCornerGeometry(hpR2), linspace(-25, 25, 21), 0);
gate2 = checkRulesGate(vp2, sweepF, sweepR2, pkgF);
row2 = gate2.report(strcmp({gate2.report.rule}, 'V.1.2'));
verifyTrue(testCase, row2.pass);
end

function testGatePassesForLegalCandidate(testCase)
% A candidate with the wheelbase pushed back over 1525 mm AND dampers that
% compress in bump passes every checked rule, including V.3.1.1's
% stroke-limited usable travel. (The placeholder bellcranks EXTEND the
% damper in bump, a design finding; the damper motion is mirrored about
% ride height here to stand in for a corrected installation.)
[hpF, hpR, vp] = makeChassisCandidate(placeholderFrontHardpoints(), placeholderRearHardpoints(), vehicleParams(), ...
    struct('wheelbaseDeltaMm', 10));   % placeholder fixture (1520 mm, damper extends in bump)
dF = deriveCornerGeometry(hpF); dR = deriveCornerGeometry(hpR);
sweepF = mirrorDamper(runCornerSweep(hpF, dF, linspace(-25, 25, 21), 0));
sweepR = mirrorDamper(runCornerSweep(hpR, dR, linspace(-25, 25, 21), 0));
gridF = runSteerBumpGrid(hpF, dF, linspace(-25, 25, 5), linspace(-15, 15, 3));
pkgF = computePackagingClearance(hpF, gridF);
gate = checkRulesGate(vp, sweepF, sweepR, pkgF);
verifyTrue(testCase, gate.allPass, strjoin(gate.failReasons, '; '));
verifyEqual(testCase, gate.nFailed, 0);
verifyEmpty(testCase, gate.failReasons);
end

function testGateFailsWhenDamperExtendsInBump(testCase)
% R1-S2: the shipped placeholder bellcranks lengthen the damper in bump --
% a coil-over cannot hold the car up that way, so V.3.1.1 must fail
hpF = placeholderFrontHardpoints(); hpR = placeholderRearHardpoints(); vp = vehicleParams();   % fixture
sweepF = runCornerSweep(hpF, deriveCornerGeometry(hpF), linspace(-10, 10, 11), 0);
sweepR = runCornerSweep(hpR, deriveCornerGeometry(hpR), linspace(-10, 10, 11), 0);
pkg.lowestZ = 100;
rep = checkFSAERulesCompliance(vp, sweepF, sweepR, pkg);
rows = rep(contains({rep.name}, 'damper compresses'));
verifyNumElements(testCase, rows, 2);
verifyGreaterThan(testCase, rows(1).value, 0);          % extends in bump
verifyFalse(testCase, rows(1).pass);
verifyTrue(testCase, mirrorDamperPasses(sweepF));
end

function ok = mirrorDamperPasses(sweep)
s2 = mirrorDamper(sweep);
ok = all(s2.motionRatio(~isnan(s2.motionRatio)) < 0);
end

function sweep = mirrorDamper(sweep)
% reflect the damper-length curve about its ride-height value (same stroke
% used, opposite direction) -- a stand-in for a corrected installation
[~, k] = min(abs(sweep.wheelTravel));
L0 = sweep.damperLength(k);
sweep.damperLength = 2 * L0 - sweep.damperLength;
sweep.motionRatio = -sweep.motionRatio;
end
