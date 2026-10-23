function tests = test_pushrodAttachment
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testUprightAttachmentMatchesReferenceAtZeroTravel(testCase)
% Untested code path in the shipped config (which uses 'lower' attachment):
% for 'upright' attachment, the pushrod point should transform exactly
% like any other upright-fixed point (e.g. TRO) - in particular, at the
% reference pose (thetaL=0, rackDisp=0) it must come back out unchanged.
hp = frontHardpoints();
hp.pushrod.attachedTo = 'upright';
hp.pushrod.inboardOnArm = hp.upper.ballJoint0 + [5, -10, 15];  % arbitrary rigid offset
d = deriveCornerGeometry(hp);
[pose, flags] = solveCornerPose(hp, d, 0, 0);
verifyTrue(testCase, flags.converged);
p = getPushrodInboardPoint(hp, pose);
verifyEqual(testCase, p, hp.pushrod.inboardOnArm, 'AbsTol', 1e-6);
end

function testUprightAttachmentPreservesRigidDistanceToBallJoint(testCase)
% The pushrod point is rigidly attached to the upright, so its distance to
% the (also upright-fixed) upper ball joint must stay constant as the
% corner articulates, regardless of thetaL.
hp = frontHardpoints();
hp.pushrod.attachedTo = 'upright';
hp.pushrod.inboardOnArm = hp.upper.ballJoint0 + [5, -10, 15];
d = deriveCornerGeometry(hp);
d0 = norm(hp.pushrod.inboardOnArm - hp.upper.ballJoint0);
for thL = [-10, -5, 5, 10]
    [pose, flags] = solveCornerPose(hp, d, thL, 0);
    if flags.converged
        p = getPushrodInboardPoint(hp, pose);
        verifyEqual(testCase, norm(p - pose.UBJ), d0, 'AbsTol', 1e-6);
    end
end
end

function testLowerAttachmentMatchesLowerWishboneRotation(testCase)
% Sanity-check the 'lower' attachment path (the one actually used by the
% shipped config) against the primitive it should be equivalent to.
hp = frontHardpoints();
d = deriveCornerGeometry(hp);
[pose, flags] = solveCornerPose(hp, d, 8, 0);
verifyTrue(testCase, flags.converged);
p = getPushrodInboardPoint(hp, pose);
expected = rotatePointAboutAxis(hp.pushrod.inboardOnArm, hp.lower.axisPoint, hp.lower.axisDir, pose.thetaL);
verifyEqual(testCase, p, expected, 'AbsTol', 1e-9);
end
