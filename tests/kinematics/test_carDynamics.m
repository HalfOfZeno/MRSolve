function tests = test_carDynamics
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testRollAngleDegZeroAtZeroLatAccel(testCase)
vp = vehicleParams();
lt = computeLoadTransfer(vp, 40, 50, 80, 90, 0);
verifyEqual(testCase, lt.rollAngleDeg, 0, 'AbsTol', 1e-9);
end

function testRollAngleDegSignMatchesLatAccel(testCase)
% Positive ayG must produce a positive rollAngleDeg (and negative ->
% negative) for any physically sane placeholder values (positive sprung
% mass, positive roll stiffness, CG above the roll axis) - this is the
% quasi-static single-DOF roll gradient core/runLateralGSweep.m relies on
% to turn a lateral-g into a shared chassis roll target.
vp = vehicleParams();
ltPos = computeLoadTransfer(vp, 40, 50, 80, 90, 1.2);
ltNeg = computeLoadTransfer(vp, 40, 50, 80, 90, -1.2);
verifyGreaterThan(testCase, ltPos.rollAngleDeg, 0);
verifyLessThan(testCase, ltNeg.rollAngleDeg, 0);
verifyEqual(testCase, ltPos.rollAngleDeg, -ltNeg.rollAngleDeg, 'AbsTol', 1e-9);
end

function testLateralGSweepIsRideHeightAtZeroAyG(testCase)
% At ayG=0 every corner must converge with essentially zero wheel travel
% and zero commanded thetaL/thetaR - i.e. the sweep's zero point really is
% ride height, not some offset condition.
hpFL = frontHardpoints();
hpRL = rearHardpoints();
vp = vehicleParams();
csweep = runLateralGSweep(hpFL, hpRL, vp, [-0.5, 0, 0.5]);
idx0 = find(csweep.ayG == 0, 1, 'first');
verifyTrue(testCase, ~isempty(idx0));
verifyTrue(testCase, csweep.convergedAll(idx0));
verifyEqual(testCase, csweep.thetaFront(idx0), 0, 'AbsTol', 1e-6);
verifyEqual(testCase, csweep.thetaRear(idx0), 0, 'AbsTol', 1e-6);
travelFL = csweep.poseFL{idx0}.wheelCenter(3) - hpFL.wheel.center0(3);
verifyEqual(testCase, travelFL, 0, 'AbsTol', 1e-4);
end

function testLateralGSweepRollDirectionConsistentAcrossAxles(testCase)
% Whichever side compresses at the front under a nonzero lateral-g must be
% the SAME side that compresses at the rear (one shared chassis roll angle
% drives both axles) - a coupling-logic regression check, not just a
% single-axle kinematics check.
hpFL = frontHardpoints();
hpRL = rearHardpoints();
vp = vehicleParams();
csweep = runLateralGSweep(hpFL, hpRL, vp, 0.8);
verifyTrue(testCase, csweep.convergedAll(1));
travelFL = csweep.poseFL{1}.wheelCenter(3) - hpFL.wheel.center0(3);
travelFR = csweep.poseFR{1}.wheelCenter(3) - mirrorHardpoints(hpFL).wheel.center0(3);
travelRL = csweep.poseRL{1}.wheelCenter(3) - hpRL.wheel.center0(3);
travelRR = csweep.poseRR{1}.wheelCenter(3) - mirrorHardpoints(hpRL).wheel.center0(3);
verifySameSign(testCase, travelFL - travelFR, travelRL - travelRR);
end

function testPlotCarAssembly3DDrawsSubsetOfCorners(testCase)
% A 2-wheel (front axle only) view must draw without error and without
% requiring the rear corners to be present at all.
hpFL = frontHardpoints();
d = deriveCornerGeometry(hpFL);
[pose, flags] = solveCornerPose(hpFL, d, 5, 0);
verifyTrue(testCase, flags.converged);
hpFR = mirrorHardpoints(hpFL);
dR = deriveCornerGeometry(hpFR);
[poseR, flagsR] = solveCornerPose(hpFR, dR, 5, 0);
verifyTrue(testCase, flagsR.converged);

fig = figure('Visible', 'off');
ax = axes(fig);
corners = struct();
corners.FL = struct('hp', hpFL, 'pose', pose, 'thetaBc', []);
corners.FR = struct('hp', hpFR, 'pose', poseR, 'thetaBc', []);
plotCarAssembly3D(corners, ax);
verifyTrue(testCase, isgraphics(ax));
close(fig);
end

function verifySameSign(testCase, a, b)
verifyTrue(testCase, sign(a) == sign(b), sprintf('Expected same sign, got %.4f and %.4f', a, b));
end
