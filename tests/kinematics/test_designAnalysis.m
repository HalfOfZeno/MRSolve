function tests = test_designAnalysis
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testRollSweepSignConvention(testCase)
% Locks in the verified roll sign convention: applying the SAME signed
% thetaL to a corner and to its mirrored counterpart must give OPPOSITE-
% sign wheel travel (roll), not the same sign (heave). If this ever
% starts failing, something about mirrorHardpoints.m or the solver's
% rotation-sense changed - do not "fix" runRollSweep.m to negate the
% right side without re-deriving the sign convention from scratch.
hp = frontHardpoints();
roll = runRollSweep(hp, 10, 0);
verifyTrue(testCase, roll.converged(1));
verifyGreaterThan(testCase, roll.travelL(1), 0);
verifyLessThan(testCase, roll.travelR(1), 0);
end

function testRollCenterPairedMatchesSingleSideAtRideHeight(testCase)
% At thetaL=0 (symmetric ride height), the true paired roll-centre
% construction must agree with the pre-existing single-side
% computeRollCenterFV.m approximation, since the two methods are
% mathematically equivalent exactly at the symmetric state - this is the
% key cross-validation that the new paired construction is correct, not
% just "a different number".
hp = frontHardpoints();
d = deriveCornerGeometry(hp);
[poseRide, flags] = solveCornerPose(hp, d, 0, 0);
verifyTrue(testCase, flags.converged);
rcSingle = computeRollCenterFV(hp, poseRide);

roll = runRollSweep(hp, 0, 0);
verifyEqual(testCase, roll.rcHeight(1), rcSingle, 'AbsTol', 1e-6);
verifyEqual(testCase, roll.rcY(1), 0, 'AbsTol', 1e-6);
end

function testPointToCylinderClearanceAnnulus(testCase)
center = [0 0 0]; axisDir = [0 1 0]; outerR = 200; halfLen = 100; innerR = 100;
% Radially inside the hub-exclusion zone, within the axial band -> Inf
c1 = pointToCylinderClearance([50 0 0], center, axisDir, outerR, halfLen, innerR);
verifyEqual(testCase, c1, Inf);
% Radially inside the tyre annulus material, within axial band -> negative
c2 = pointToCylinderClearance([150 0 0], center, axisDir, outerR, halfLen, innerR);
verifyLessThan(testCase, c2, 0);
verifyEqual(testCase, c2, 150 - outerR, 'AbsTol', 1e-9);
% Clearly outside everything -> positive, matches simple radial distance
c3 = pointToCylinderClearance([300 0 0], center, axisDir, outerR, halfLen, innerR);
verifyEqual(testCase, c3, 300 - outerR, 'AbsTol', 1e-9);
end

function testWheelRateAndRideFrequency(testCase)
wr = computeWheelRate(40, 0.25);   % 40 N/mm spring, installRatio 0.25 (MR=0.5)
verifyEqual(testCase, wr, 10, 'AbsTol', 1e-9);
f = computeRideFrequency(wr, 25);  % k=10 N/mm=10000 N/m, m=25kg
expected = (1/(2*pi)) * sqrt(10000/25);
verifyEqual(testCase, f, expected, 'AbsTol', 1e-9);
% tyre in series: 10 N/mm wheel + 40 N/mm tyre -> 8 N/mm ride rate
fT = computeRideFrequency(wr, 25, 40);
verifyEqual(testCase, fT, (1/(2*pi)) * sqrt(8000/25), 'AbsTol', 1e-9);
verifyEqual(testCase, computeRideFrequency(wr, 25, Inf), expected, 'AbsTol', 1e-12);
end

function testRollStiffnessArbIsAdditive(testCase)
vp = vehicleParams();
vp.arbStiffnessFront = 0;
[KphiNoArb, ~, ~] = computeRollStiffness(vp, 8, 9);
vp.arbStiffnessFront = 15;
[KphiWithArb, ~, ~] = computeRollStiffness(vp, 8, 9);
verifyEqual(testCase, KphiWithArb - KphiNoArb, 15, 'AbsTol', 1e-9);
end

function testLoadTransferZeroAtZeroLatAccel(testCase)
vp = vehicleParams();
lt = computeLoadTransfer(vp, 40, 50, 80, 90, 0);
verifyEqual(testCase, lt.totalFrontN, 0, 'AbsTol', 1e-9);
verifyEqual(testCase, lt.totalRearN, 0, 'AbsTol', 1e-9);
verifyEqual(testCase, lt.outerFrontWheelN, lt.staticFrontPerWheelN, 'AbsTol', 1e-9);
% Regression test for a review-caught edge case: pctLLTFront used to be a
% raw 0/0 division at ayG=0 (NaN). Every term feeding it is proportional
% to ayG, so the ratio has a well-defined LIMIT as ayG->0 - verify it is
% finite, and that it matches the value from a small nonzero ayG
% (continuity check on the fix).
verifyFalse(testCase, isnan(lt.pctLLTFront));
ltSmall = computeLoadTransfer(vp, 40, 50, 80, 90, 1e-6);
verifyEqual(testCase, lt.pctLLTFront, ltSmall.pctLLTFront, 'AbsTol', 1e-6);
end

function testHalfShaftAnglePureLateralIsZero(testCase)
angle = computeHalfShaftAngle([0 0 0], [0 500 0]);
verifyEqual(testCase, angle, 0, 'AbsTol', 1e-9);
angle2 = computeHalfShaftAngle([0 0 0], [500 500 0]);
verifyEqual(testCase, angle2, 45, 'AbsTol', 1e-9);
end

function testMotionRatioMatchesGradientWhenFullyConverged(testCase)
% With no non-converged (NaN) steps, the NaN-safe implementation must
% reduce to exactly the same central/one-sided differences MATLAB's own
% gradient() uses - this is not a new formula, just a NaN-safe version of
% the same one.
travel = linspace(-25, 25, 11);
damper = 200 + 0.3*travel + 0.002*travel.^2;   % smooth, nothing degenerate
mrNew = computeMotionRatios(travel, damper);
mrRef = gradient(damper, travel);
verifyEqual(testCase, mrNew, mrRef, 'AbsTol', 1e-9);
end

function testMotionRatioNonConvergedStepDoesNotPoisonNeighbours(testCase)
% Regression test for a review-caught bug: computeMotionRatios.m used to
% call gradient() directly on data containing NaNs (from a non-converged
% sweep step, see core/runCornerSweep.m), which silently poisoned the
% motion ratio at the NEIGHBOURING, otherwise perfectly valid, steps too
% (gradient's central difference needs both neighbours). A single dropped
% step in the middle of an otherwise smooth sweep must leave its immediate
% neighbours with a finite, correctly-computed one-sided-difference value.
travel = linspace(-25, 25, 11);
damper = 200 + 0.3*travel + 0.002*travel.^2;
damperWithGap = damper;
damperWithGap(6) = NaN;   % simulate step 6 not converging
travelWithGap = travel;
travelWithGap(6) = NaN;

mr = computeMotionRatios(travelWithGap, damperWithGap);
verifyTrue(testCase, isnan(mr(6)));
verifyFalse(testCase, isnan(mr(5)));
verifyFalse(testCase, isnan(mr(7)));
% Neighbours should fall back to a one-sided difference against their OWN
% valid side, not silently reuse the poisoned central-difference value.
expected5 = (damper(5) - damper(4)) / (travel(5) - travel(4));
expected7 = (damper(8) - damper(7)) / (travel(8) - travel(7));
verifyEqual(testCase, mr(5), expected5, 'AbsTol', 1e-9);
verifyEqual(testCase, mr(7), expected7, 'AbsTol', 1e-9);
% Points further away, unaffected by the gap, should still match gradient().
mrRef = gradient(damper, travel);
verifyEqual(testCase, mr(2), mrRef(2), 'AbsTol', 1e-9);
verifyEqual(testCase, mr(10), mrRef(10), 'AbsTol', 1e-9);
end
