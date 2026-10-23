function tests = test_chassisCandidate
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testTranslateShiftsPointsNotDirections(testCase)
hp = frontHardpoints();
hpT = translateHardpointsRigid(hp, 100, 0, 0);
verifyEqual(testCase, hpT.upper.ballJoint0, hp.upper.ballJoint0 + [100,0,0], 'AbsTol', 1e-9);
verifyEqual(testCase, hpT.tie.inner0, hp.tie.inner0 + [100,0,0], 'AbsTol', 1e-9);
verifyEqual(testCase, hpT.upper.axisDir, hp.upper.axisDir, 'AbsTol', 1e-12);
verifyEqual(testCase, hpT.tie.rackAxisDir, hp.tie.rackAxisDir, 'AbsTol', 1e-12);
verifyEqual(testCase, hpT.upper.legSpread, hp.upper.legSpread);
verifyEqual(testCase, hpT.wheel.staticRadius, hp.wheel.staticRadius);
end

function testTranslationIsKinematicallyInvisible(testCase)
% A rigidly-translated corner must solve to the IDENTICAL camber/toe/travel
% as the original - only its absolute position changes (see
% translateHardpointsRigid.m's header for why this must be exact).
hp = frontHardpoints();
hpT = translateHardpointsRigid(hp, 37, -12, 5);
d = deriveCornerGeometry(hp);
dT = deriveCornerGeometry(hpT);
[pose, flags] = solveCornerPose(hp, d, 8, 3);
[poseT, flagsT] = solveCornerPose(hpT, dT, 8, 3);
verifyTrue(testCase, flags.converged);
verifyTrue(testCase, flagsT.converged);
[camber, toe] = computeCamberToe(pose.spinAxis);
[camberT, toeT] = computeCamberToe(poseT.spinAxis);
verifyEqual(testCase, camberT, camber, 'AbsTol', 1e-8);
verifyEqual(testCase, toeT, toe, 'AbsTol', 1e-8);
travel = pose.wheelCenter(3) - hp.wheel.center0(3);
travelT = poseT.wheelCenter(3) - hpT.wheel.center0(3);
verifyEqual(testCase, travelT, travel, 'AbsTol', 1e-8);
end

function testMakeChassisCandidateWheelbaseDelta(testCase)
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
deltas = struct('label', 'WB+20', 'wheelbaseDeltaMm', 20);
[hpFOut, hpROut, vpOut, label] = makeChassisCandidate(hpF, hpR, vp, deltas);
verifyEqual(testCase, label, 'WB+20');
verifyEqual(testCase, vpOut.wheelbase, vp.wheelbase + 20, 'AbsTol', 1e-9);
verifyEqual(testCase, hpFOut.upper.ballJoint0, hpF.upper.ballJoint0, 'AbsTol', 1e-9);
verifyEqual(testCase, hpROut.upper.ballJoint0, hpR.upper.ballJoint0 + [20,0,0], 'AbsTol', 1e-9);
end

function testMakeChassisCandidateTrackDelta(testCase)
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
deltas = struct('label', 'TF+30', 'trackFrontDeltaMm', 30);
[hpFOut, ~, vpOut] = makeChassisCandidate(hpF, hpR, vp, deltas);
verifyEqual(testCase, vpOut.trackFront, vp.trackFront + 30, 'AbsTol', 1e-9);
verifyEqual(testCase, hpFOut.wheel.center0, hpF.wheel.center0 + [0,15,0], 'AbsTol', 1e-9);
end

function testMakeChassisCandidateDefaultsToNoChange(testCase)
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
[hpFOut, hpROut, vpOut, label] = makeChassisCandidate(hpF, hpR, vp, struct());
verifyEqual(testCase, label, 'candidate');
verifyEqual(testCase, vpOut.wheelbase, vp.wheelbase, 'AbsTol', 1e-9);
verifyEqual(testCase, hpFOut.upper.ballJoint0, hpF.upper.ballJoint0, 'AbsTol', 1e-9);
verifyEqual(testCase, hpROut.upper.ballJoint0, hpR.upper.ballJoint0, 'AbsTol', 1e-9);
end
