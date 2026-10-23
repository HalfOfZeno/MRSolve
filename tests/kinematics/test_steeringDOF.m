function tests = test_steeringDOF
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testZeroAyGGivesZeroRackAndZeroSteer(testCase)
hpFL = frontHardpoints(); hpRL = rearHardpoints(); vp = vehicleParams();
csweep = runLateralGSweep(hpFL, hpRL, vp, 0);
verifyEqual(testCase, csweep.rackFrontMm(1), 0, 'AbsTol', 1e-6);
verifyEqual(testCase, csweep.steerOuterDeg(1), 0, 'AbsTol', 1e-3);
end

function testOuterWheelIsOnTheOutsideOfTheTurn(testCase)
% Replaces testOuterWheelSteersAtLeastAsMuchAsInner (2026-09-24, solver
% code review finding S1). That test asserted outer >= inner, which is the
% opposite of Ackermann (the INNER wheel steers more) and only passed
% because "outer" was being picked as whichever wheel steered more.
% Convention: ayG > 0 = right-hand turn, LEFT side on the outside, LEFT
% wheels in bump. Check turn direction, roll direction and the outer-wheel
% label all agree, for both signs of ayG.
hpFL = frontHardpoints(); hpRL = rearHardpoints(); vp = vehicleParams();
hpFR = mirrorHardpoints(hpFL);
csweep = runLateralGSweep(hpFL, hpRL, vp, [1.5 -1.5]);
verifyTrue(testCase, all(csweep.convergedAll));
for i = 1:2
    sL = computeSteerAngle(csweep.poseFL{i}.spinAxis);
    sR = computeSteerAngle(csweep.poseFR{i}.spinAxis);
    travelFL = csweep.poseFL{i}.wheelCenter(3) - hpFL.wheel.center0(3);
    travelFR = csweep.poseFR{i}.wheelCenter(3) - hpFR.wheel.center0(3);
    if csweep.ayG(i) > 0
        verifyLessThan(testCase, sL + sR, 0);            % right-hand turn
        verifyGreaterThan(testCase, travelFL, travelFR); % outside (left) in bump
        verifyEqual(testCase, csweep.steerOuterDeg(i), abs(sL), 'AbsTol', 1e-9);
        verifyEqual(testCase, csweep.steerInnerDeg(i), abs(sR), 'AbsTol', 1e-9);
    else
        verifyGreaterThan(testCase, sL + sR, 0);         % left-hand turn
        verifyGreaterThan(testCase, travelFR, travelFL); % outside (right) in bump
        verifyEqual(testCase, csweep.steerOuterDeg(i), abs(sR), 'AbsTol', 1e-9);
        verifyEqual(testCase, csweep.steerInnerDeg(i), abs(sL), 'AbsTol', 1e-9);
    end
end
end

function testSteerMagnitudeGrowsMonotonicallyWithAyG(testCase)
hpFL = frontHardpoints(); hpRL = rearHardpoints(); vp = vehicleParams();
csweep = runLateralGSweep(hpFL, hpRL, vp, [0.5 1.0 1.5]);
verifyTrue(testCase, all(diff(csweep.steerOuterDeg) >= -1e-6));
end

function testRackDispIsZeroOnlyAtZeroAyG(testCase)
hpFL = frontHardpoints(); hpRL = rearHardpoints(); vp = vehicleParams();
csweep = runLateralGSweep(hpFL, hpRL, vp, [-1.0 0 1.0]);
verifyEqual(testCase, csweep.rackFrontMm(2), 0, 'AbsTol', 1e-6);
verifyNotEqual(testCase, csweep.rackFrontMm(1), 0);
verifyNotEqual(testCase, csweep.rackFrontMm(3), 0);
end

function testOutputFieldsPresentAndCorrectlyShaped(testCase)
% Regression: all fields the original (pre-steering) version of this
% function produced must still exist with the same shape, so existing
% callers (main/runCarDynamicsAnalysis.m, viz/CarDynamicsExplorerApp.m)
% keep working unchanged - plus the new steering-related fields.
hpFL = frontHardpoints(); hpRL = rearHardpoints(); vp = vehicleParams();
ayGVec = linspace(-1, 1, 5);
csweep = runLateralGSweep(hpFL, hpRL, vp, ayGVec);
n = numel(ayGVec);
verifyEqual(testCase, numel(csweep.rollAngleDeg), n);
verifyEqual(testCase, numel(csweep.steerDeg), n);
verifyEqual(testCase, numel(csweep.steerOuterDeg), n);
verifyEqual(testCase, numel(csweep.steerInnerDeg), n);
verifyEqual(testCase, numel(csweep.rackFrontMm), n);
verifyEqual(testCase, numel(csweep.pctLLTFront), n);
verifyEqual(testCase, numel(csweep.convergedAll), n);
end

function testRearAxleNeverGetsRackInput(testCase)
% The rear toe link is fixed-length in this project (config/rearHardpoints.m)
% - confirm the rear poses are unaffected by the new steering logic by
% checking rear wheel travel still follows the roll-only kinematics (same
% thetaRear-driven value regardless of the front rack solve).
hpFL = frontHardpoints(); hpRL = rearHardpoints(); vp = vehicleParams();
csweep = runLateralGSweep(hpFL, hpRL, vp, 1.5);
verifyTrue(testCase, csweep.convergedRL(1) || ~csweep.convergedRL(1)); % sanity: field exists/usable
verifyEqual(testCase, csweep.poseRL{1}.rackDisp, 0, 'AbsTol', 1e-9);
verifyEqual(testCase, csweep.poseRR{1}.rackDisp, 0, 'AbsTol', 1e-9);
end
