function tests = test_ackermann
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testOuterWheelFollowsTurnDirection(testCase)
% Outer/inner must come from the TURN DIRECTION, not from which wheel
% steers more (2026-09-24 fix, solver code review finding S1). Both front
% wheels steer the same way for a common rack input (computeSteerAngle.m:
% > 0 = left turn); in a left turn the LEFT wheel is the inner one.
% Mirrored rack sweeps must give mirrored results.
hpFL = frontHardpoints();
hpFR = mirrorHardpoints(hpFL);
dFL = deriveCornerGeometry(hpFL);
dFR = deriveCornerGeometry(hpFR);
vp = vehicleParams();

rackRange = linspace(4, 20, 5);   % avoid rack=0: outer/inner is a tie there
ackPos = computeAckermannSweep(hpFL, hpFR, dFL, dFR, vp, rackRange);
ackNeg = computeAckermannSweep(hpFL, hpFR, dFL, dFR, vp, -rackRange);

verifyTrue(testCase, all(ackPos.converged));
verifyTrue(testCase, all(ackNeg.converged));

% both wheels steer the same way for a common rack input
verifyTrue(testCase, all(sign(ackPos.steerLeft) == sign(ackPos.steerRight)));
verifyTrue(testCase, all(sign(ackNeg.steerLeft) == sign(ackNeg.steerRight)));

% outer side is the one AWAY from the turn centre
turnsLeftPos = (ackPos.steerLeft + ackPos.steerRight) > 0;
verifyEqual(testCase, ackPos.isLeftOuter, ~turnsLeftPos);
verifyTrue(testCase, all(ackPos.isLeftOuter ~= ackNeg.isLeftOuter));

% outerDeg/innerDeg are the magnitudes of the wheels on those sides
expectOuterPos = abs(ackPos.steerRight);
expectOuterPos(ackPos.isLeftOuter) = abs(ackPos.steerLeft(ackPos.isLeftOuter));
verifyEqual(testCase, ackPos.outerDeg, expectOuterPos, 'AbsTol', 1e-12);

% mirror symmetry
verifyEqual(testCase, ackPos.outerDeg, ackNeg.outerDeg, 'AbsTol', 1e-6);
verifyEqual(testCase, ackPos.innerDeg, ackNeg.innerDeg, 'AbsTol', 1e-6);
verifyEqual(testCase, ackPos.pctAckermann, ackNeg.pctAckermann, 'AbsTol', 1e-6);
end

function testPctAckermannSignMatchesInnerVsOuter(testCase)
% Regression for finding S1: the old "larger angle = outer" rule forced
% pctAckermann <= 0 for every geometry. With turn-direction classification
% the sign must follow the physics: inner steering MORE than outer = pro-
% Ackermann = positive. (The shipped hardpoints are mildly pro-Ackermann,
% about +4%, which the old code reported as about -4%.)
hpFL = frontHardpoints();
hpFR = mirrorHardpoints(hpFL);
ack = computeAckermannSweep(hpFL, hpFR, deriveCornerGeometry(hpFL), ...
    deriveCornerGeometry(hpFR), vehicleParams(), [-15 -8 8 15]);
verifyTrue(testCase, all(ack.converged));
verifyEqual(testCase, sign(ack.pctAckermann), sign(ack.innerDeg - ack.outerDeg));
verifyGreaterThan(testCase, ack.pctAckermann, 0);
end

function testAckermannIdealInnerMatchesFormula(testCase)
% The ideal inner angle must be >= the outer angle (the inner wheel turns
% tighter around a common corner centre) and match an independent
% evaluation of the same geometric relation, using the TRUE outer wheel.
hpFL = frontHardpoints();
hpFR = mirrorHardpoints(hpFL);
dFL = deriveCornerGeometry(hpFL);
dFR = deriveCornerGeometry(hpFR);
vp = vehicleParams();

ack = computeAckermannSweep(hpFL, hpFR, dFL, dFR, vp, 10);
verifyTrue(testCase, ack.converged);
outerDeg = ack.outerDeg;
% steering-pivot (kingpin ground intercept) spacing, from the hardpoints
LBJ = hpFL.lower.ballJoint0; UBJ = hpFL.upper.ballJoint0;
tg = (hpFL.wheel.center0(3) - hpFL.wheel.staticRadius - LBJ(3)) / (UBJ(3) - LBJ(3));
tPiv = 2 * abs(LBJ(2) + tg * (UBJ(2) - LBJ(2)));
verifyEqual(testCase, ack.pivotTrackMm, tPiv, 'AbsTol', 1e-9);
verifyLessThan(testCase, ack.pivotTrackMm, vp.trackFront);   % positive scrub radius
expectedIdealInner = atand( vp.wheelbase / (vp.wheelbase/tand(outerDeg) - tPiv) );
verifyEqual(testCase, ack.idealInnerFromOuter, expectedIdealInner, 'AbsTol', 1e-6);
verifyGreaterThanOrEqual(testCase, ack.idealInnerFromOuter, outerDeg - 1e-9);
end
