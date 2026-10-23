function tests = test_signConventions
%TEST_SIGNCONVENTIONS Locks in the per-side sign conventions fixed on
%   2026-09-24 (solver code review, finding S2). Each check compares the
%   reported number against the PHYSICAL geometry of the solved pose, not
%   against another output of the same function.
%     camber < 0  : top of wheel leans inboard
%     toe    > 0  : toe-out (leading edge points outboard)
%     KPI    > 0  : top of kingpin axis inboard of bottom
%     scrub  > 0  : kingpin ground point inboard of contact-patch centre
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testCamberSignMatchesWheelTopPosition(testCase)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
for th = [-5 5]
    [p, f] = solveCornerPose(hp, d, th, 0);
    verifyTrue(testCase, f.converged);
    a = p.spinAxis / norm(p.spinAxis);
    up = [0 0 1] - dot([0 0 1], a) * a; up = up / norm(up);
    topInboard = abs(p.wheelCenter(2) + hp.wheel.staticRadius*up(2)) < abs(p.wheelCenter(2));
    cam = computeCamberToe(p.spinAxis, hp.side);
    verifyEqual(testCase, cam < 0, topInboard, sprintf('thetaL=%g: camber %.3f vs top-inboard %d', th, cam, topInboard));
end
end

function testLeftAndRightAgreeForSamePhysicalState(testCase)
% Same physical bump on FL and FR (mirrored corner: opposite thetaL) must
% report the SAME camber and toe.
hpL = frontHardpoints(); hpR = mirrorHardpoints(hpL);
[pL, fL] = solveCornerPose(hpL, deriveCornerGeometry(hpL),  5, 0);
[pR, fR] = solveCornerPose(hpR, deriveCornerGeometry(hpR), -5, 0);
verifyTrue(testCase, fL.converged && fR.converged);
verifyEqual(testCase, pR.wheelCenter(3) - hpR.wheel.center0(3), ...
    pL.wheelCenter(3) - hpL.wheel.center0(3), 'AbsTol', 1e-6);
[camL, toeL] = computeCamberToe(pL.spinAxis, 'L');
[camR, toeR] = computeCamberToe(pR.spinAxis, 'R');
verifyEqual(testCase, camR, camL, 'AbsTol', 1e-9);
verifyEqual(testCase, toeR, toeL, 'AbsTol', 1e-9);
[~, kL] = computeCasterKPI(pL.kingpinDir, 'L');
[~, kR] = computeCasterKPI(pR.kingpinDir, 'R');
verifyEqual(testCase, kR, kL, 'AbsTol', 1e-9);
end

function testToeOutPositiveAndSteerAngleSameSignBothSides(testCase)
% A left turn (steer angle > 0) swings BOTH headings toward +Y: that is
% toe-OUT for the left wheel (+) and toe-IN for the right wheel (-).
hpL = frontHardpoints(); hpR = mirrorHardpoints(hpL);
rack = 10;
[pL, fL] = solveCornerPose(hpL, deriveCornerGeometry(hpL), 0,  rack);
[pR, fR] = solveCornerPose(hpR, deriveCornerGeometry(hpR), 0, -rack);
verifyTrue(testCase, fL.converged && fR.converged);
sL = computeSteerAngle(pL.spinAxis); sR = computeSteerAngle(pR.spinAxis);
verifyEqual(testCase, sign(sL), sign(sR));
[~, toeL] = computeCamberToe(pL.spinAxis, 'L');
[~, toeR] = computeCamberToe(pR.spinAxis, 'R');
verifyEqual(testCase, sign(toeL), sign(sL));
verifyEqual(testCase, sign(toeR), -sign(sR));
verifyEqual(testCase, toeL, sL, 'AbsTol', 1e-12);   % left toe == vehicle steer angle
end

function testKpiAndScrubPositiveForConventionalGeometry(testCase)
% Shipped front corner at ride: kingpin top (UBJ) is inboard of the bottom
% (LBJ) and meets the ground inboard of the contact patch -> both positive.
for side = {'L', 'R'}
    hp = frontHardpoints();
    if strcmp(side{1}, 'R'), hp = mirrorHardpoints(hp); end
    [p, f] = solveCornerPose(hp, deriveCornerGeometry(hp), 0, 0);
    verifyTrue(testCase, f.converged);
    verifyLessThan(testCase, abs(p.UBJ(2)), abs(p.LBJ(2)));    % geometry check
    [~, kpi, kUp] = computeCasterKPI(p.kingpinDir, hp.side);
    verifyGreaterThan(testCase, kpi, 0);
    cp = p.wheelCenter; cp(3) = 0;
    [scrub, trail, gp] = computeScrubCasterTrail(p.LBJ, kUp, cp, hp.side);
    verifyLessThan(testCase, abs(gp(2)), abs(cp(2)));          % ground point inboard
    verifyGreaterThan(testCase, scrub, 0);
    verifyGreaterThan(testCase, trail, 0);
end
end

function testStaticCamberReportedWithSameSignBothSides(testCase)
% R3-S1: a static camber of -1.5 deg (top inboard) must read -1.5 deg on
% BOTH sides at ride height, with the wheel tops leaning toward the car
hpL = frontHardpoints(); hpL.wheel.staticCamber0 = -1.5;
hpR = mirrorHardpoints(hpL);
[pL, fL] = solveCornerPose(hpL, deriveCornerGeometry(hpL), 0, 0);
[pR, fR] = solveCornerPose(hpR, deriveCornerGeometry(hpR), 0, 0);
verifyTrue(testCase, fL.converged && fR.converged);
cL = computeCamberToe(pL.spinAxis, 'L');
cR = computeCamberToe(pR.spinAxis, 'R');
verifyEqual(testCase, cL, -1.5, 'AbsTol', 1e-6);
verifyEqual(testCase, cR, -1.5, 'AbsTol', 1e-6);
end
