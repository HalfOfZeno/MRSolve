function tests = test_cornerSolve
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testZeroTravelMatchesReference(testCase)
hp = frontHardpoints();
d = deriveCornerGeometry(hp);
[pose, flags] = solveCornerPose(hp, d, 0, 0);
verifyTrue(testCase, flags.converged);
verifyEqual(testCase, pose.UBJ, hp.upper.ballJoint0, 'AbsTol', 1e-6);
verifyEqual(testCase, pose.LBJ, hp.lower.ballJoint0, 'AbsTol', 1e-6);
verifyEqual(testCase, pose.TRO, hp.tie.outer0, 'AbsTol', 1e-4);
end

function testKingpinAndTieRodLengthConserved(testCase)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
for thL = [-10 -5 5 10]
    [pose, flags] = solveCornerPose(hp, d, thL, 0);
    if flags.converged
        verifyEqual(testCase, norm(pose.UBJ - pose.LBJ), d.kingpinLength0, 'AbsTol', 1e-6);
        verifyEqual(testCase, norm(pose.TRO - pose.TRI), d.tieRodLength0, 'AbsTol', 1e-4);
    end
end
end

function testRearCornerSolves(testCase)
hp = rearHardpoints(); d = deriveCornerGeometry(hp);
[pose, flags] = solveCornerPose(hp, d, 5, 0);
verifyTrue(testCase, flags.converged);
verifyEqual(testCase, norm(pose.UBJ - pose.LBJ), d.kingpinLength0, 'AbsTol', 1e-6);
end

function testMirrorHardpointsNegatesY(testCase)
hpL = frontHardpoints();
hpR = mirrorHardpoints(hpL);
verifyEqual(testCase, hpR.upper.ballJoint0(2), -hpL.upper.ballJoint0(2), 'AbsTol', 1e-9);
verifyEqual(testCase, hpR.upper.ballJoint0(1), hpL.upper.ballJoint0(1), 'AbsTol', 1e-9);
end

function testBellcrankSolvesAtReferencePose(testCase)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
[pose, flags] = solveCornerPose(hp, d, 0, 0);
verifyTrue(testCase, flags.converged);
pin = getPushrodInboardPoint(hp, pose);
[~, damperLength, convBc] = solveBellcrank(hp, d, pin);
verifyTrue(testCase, convBc);
verifyEqual(testCase, damperLength, d.damperLength0, 'AbsTol', 1e-6);
end
