function tests = test_reviewFixes
%TEST_REVIEWFIXES Regression tests for the 2026-09-24 solver code review
%   fixes (S4-S12). Each check uses an independent hand construction or a
%   physical identity, not another output of the code under test.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testRollCentreMeasuredFromMovingGround(testCase)
% S4: classical graphical construction (swing arms through ball joint and
% inboard pivot, X-parallel axes), contact patch at wheelCentre_z - R.
% (the placeholder fixture has X-parallel axes; the v6 default tilts them)
hp = placeholderFrontHardpoints(); d = deriveCornerGeometry(hp);
for th = [0 5 -5]
    [p, f] = solveCornerPose(hp, d, th, 0);
    verifyTrue(testCase, f.converged);
    ic = lineIntersect2D(p.UBJ(2:3), hp.upper.axisPoint(2:3) - p.UBJ(2:3), ...
                         p.LBJ(2:3), hp.lower.axisPoint(2:3) - p.LBJ(2:3));
    zg = p.wheelCenter(3) - hp.wheel.staticRadius;
    cp = [p.wheelCenter(2), zg];
    rc = lineIntersect2D(cp, ic - cp, [0 0], [0 1]);
    verifyEqual(testCase, computeRollCenterFV(hp, p), rc(2) - zg, 'AbsTol', 1e-6);
end
end

function testAntiDiveParallelArmsMatchesMilliken(testCase)
% S6: both wishbone axes inclined by the same side-view angle alpha ->
% instant centre at infinity along that slope -> tan(theta) = tan(alpha).
% Milliken: %anti-dive = tan(theta) * (front brake fraction) * L / h.
hp = frontHardpoints(); vp = vehicleParams(); alpha = 5;
hp.upper.axisDir = [cosd(alpha) 0 sind(alpha)];
hp.lower.axisDir = [cosd(alpha) 0 sind(alpha)];
[p, f] = solveCornerPose(hp, deriveCornerGeometry(hp), 0, 0);
verifyTrue(testCase, f.converged);
expected = 100 * tand(alpha) * vp.frontBrakeBias * vp.wheelbase / vp.cgHeight;
verifyEqual(testCase, computeAntiGeometry(hp, p, vp, 'antiDiveFront'), expected, 'RelTol', 1e-9);
end

function testAntiDiveFiniteInstantCentre(testCase)
% S6: upper axis at -10 deg, lower at 0 deg -> side-view IC at the
% intersection of the two swing-arm lines; reference point is the contact
% patch (outboard brakes). 14 Oct 2026: the lines are the arm planes' traces
% in the longitudinal plane through the wheel (the instant-axis
% construction, swingArmLine2D's `station`) - the same slopes as the old
% lines through the ball joints, at the height each plane reaches at the
% wheel's Y (1.8 % on this case).
hp = frontHardpoints(); vp = vehicleParams(); a = -10;
hp.upper.axisDir = [cosd(a) 0 sind(a)];
hp.lower.axisDir = [1 0 0];
[p, f] = solveCornerPose(hp, deriveCornerGeometry(hp), 0, 0);
verifyTrue(testCase, f.converged);
nU = cross(hp.upper.axisDir, p.UBJ - hp.upper.axisPoint); nL = cross(hp.lower.axisDir, p.LBJ - hp.lower.axisPoint);
P = ([nU; nL; 0 1 0] \ [dot(nU, p.UBJ); dot(nL, p.LBJ); p.wheelCenter(2)])';   % the instant axis pierces the wheel's longitudinal plane here
ic = P([1 3]);
cp = [p.wheelCenter(1), p.wheelCenter(3) - hp.wheel.staticRadius];
tanTheta = (ic(2) - cp(2)) / (ic(1) - cp(1));   % front: CG is +X
expected = 100 * tanTheta * vp.frontBrakeBias * vp.wheelbase / vp.cgHeight;
verifyEqual(testCase, computeAntiGeometry(hp, p, vp, 'antiDiveFront'), expected, 'RelTol', 1e-6);
end

function testShippedGeometryAntiIsStillZero(testCase)
% X-parallel wishbone axes -> horizontal side-view swing arms -> 0%.
% (placeholder fixture; the v6 default deliberately tilts the axes for anti-dive/squat)
hpF = placeholderFrontHardpoints(); hpR = placeholderRearHardpoints(); vp = vehicleParams();
[pF, ~] = solveCornerPose(hpF, deriveCornerGeometry(hpF), 0, 0);
[pR, ~] = solveCornerPose(hpR, deriveCornerGeometry(hpR), 0, 0);
verifyEqual(testCase, computeAntiGeometry(hpF, pF, vp, 'antiDiveFront'), 0, 'AbsTol', 1e-9);
verifyEqual(testCase, computeAntiGeometry(hpR, pR, vp, 'antiSquatRear'), 0, 'AbsTol', 1e-9);
verifyEqual(testCase, computeAntiGeometry(hpR, pR, vp, 'antiLiftRear'), 0, 'AbsTol', 1e-9);
end

function testUsableTravelFromStroke(testCase)
% S5/S8: synthetic damper, MR = 0.5, 50 mm stroke, 40% compressed at
% ride -> 30 mm of shortening left (60 mm wheel bump), 20 mm of extension
% left (40 mm wheel droop).
vp = vehicleParams();
vp.shockRideHeightCompressionFrac = 0.4; vp.designWheelTravelMm = [-25 25];
t = linspace(-80, 80, 161); L = 300 - 0.5 * t;
r = computeShockStrokeUsage(L, 50, t, vp);
verifyEqual(testCase, r.usableBumpMm, 60, 'AbsTol', 1e-9);
verifyEqual(testCase, r.usableDroopMm, 40, 'AbsTol', 1e-9);
verifyEqual(testCase, r.usableTotalMm, 100, 'AbsTol', 1e-9);
verifyEqual(testCase, r.usedStrokeMm, 25, 'AbsTol', 1e-9);
verifyFalse(testCase, r.exceedsLimit);
vp.designWheelTravelMm = [-45 25];   % needs 22.5 mm extension > 20 available
r2 = computeShockStrokeUsage(L, 50, t, vp);
verifyTrue(testCase, r2.exceedsLimit);
end

function testRobustFzeroPicksRootNearestGuess(testCase)
% S11: two roots (-10, +10) in the window; the continuation seed is 8.
f = @(x) (x - 10) .* (x + 10);
[x, ~, conv] = robustFzero(f, 8, 30);
verifyTrue(testCase, conv);
verifyEqual(testCase, x, 10, 'AbsTol', 1e-6);
end

function testLoadTransferMomentBalance(testCase)
% S12: with the sprung/unsprung split, the transfer moments must add up to
% the whole car's overturning moment: sum(dW_axle * track) = m*ay*h_cg.
vp = vehicleParams(); ay = 1.5;
lt = computeLoadTransfer(vp, 40, 55, 300, 350, ay);
lhs = lt.totalFrontN * vp.trackFront + lt.totalRearN * vp.trackRear;   % N*mm
rhs = ay * vp.totalMass * 9.81 * vp.cgHeight;                          % N*mm
verifyEqual(testCase, lhs, rhs, 'RelTol', 1e-9);
% ...and the WHEEL loads must carry that whole moment (R1-S1: they used to
% get +/- dW/2, i.e. half of it)
wheelMoment = (lt.outerFrontWheelN - lt.innerFrontWheelN)/2 * vp.trackFront + ...
              (lt.outerRearWheelN  - lt.innerRearWheelN)/2  * vp.trackRear;
verifyEqual(testCase, wheelMoment, rhs, 'RelTol', 1e-9);
verifyEqual(testCase, lt.outerFrontWheelN + lt.innerFrontWheelN, 2 * lt.staticFrontPerWheelN, 'RelTol', 1e-12);
verifyFalse(testCase, lt.innerFrontLifted);
end

function testHalfShaftOutboardAngle(testCase)
[aIn, aOut] = computeHalfShaftAngle([0 0 0], [0 500 0], [0 1 0]);
verifyEqual(testCase, aIn, 0, 'AbsTol', 1e-9);
verifyEqual(testCase, aOut, 0, 'AbsTol', 1e-9);
[~, aOut2] = computeHalfShaftAngle([0 0 0], [0 500 0], [0 cosd(5) sind(5)]);
verifyEqual(testCase, aOut2, 5, 'AbsTol', 1e-9);
end

function testCandidateKeepsDiffOnCentreline(testCase)
% S12: a wider rear track must not move the diff output outward.
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
[~, hpR2] = makeChassisCandidate(hpF, hpR, vp, struct('trackRearDeltaMm', 40, 'wheelbaseDeltaMm', 20));
verifyEqual(testCase, hpR2.driveshaft.inboardPoint(2), hpR.driveshaft.inboardPoint(2), 'AbsTol', 1e-12);
verifyEqual(testCase, hpR2.driveshaft.inboardPoint(1), hpR.driveshaft.inboardPoint(1) + 20, 'AbsTol', 1e-12);
verifyEqual(testCase, hpR2.wheel.center0(2), hpR.wheel.center0(2) + 20, 'AbsTol', 1e-12);
end

function testDerivedGeometryMatchesHardpoints(testCase)
geo = deriveVehicleGeometry();                       % suite default (v6)
hpF = frontHardpoints(); hpR = rearHardpoints();
verifyEqual(testCase, geo.wheelbase, hpR.wheel.center0(1) - hpF.wheel.center0(1), 'AbsTol', 1e-12);
verifyEqual(testCase, geo.trackFront, 2*hpF.wheel.center0(2), 'AbsTol', 1e-12);
verifyEqual(testCase, geo.wheelbase, 1535, 'AbsTol', 1e-9);    % team-confirmed fixed wheelbase
geoP = deriveVehicleGeometry(placeholderFrontHardpoints(), placeholderRearHardpoints());
verifyEqual(testCase, geoP.wheelbaseBallJointMm, 1517.5, 'AbsTol', 1e-9);   % placeholder fixture
end

function testSweepIsDirectionIndependent(testCase)
% R1-S3: sweeping droop->bump or bump->droop must give the same answers
% (the sweep starts at ride height and marches outward either way)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
a = runCornerSweep(hp, d, linspace(-25, 25, 51), 0);
b = runCornerSweep(hp, d, linspace(25, -25, 51), 0);
verifyEqual(testCase, a.converged, fliplr(b.converged));
ok = ~isnan(a.damperLength);
bd = fliplr(b.damperLength);
verifyEqual(testCase, a.damperLength(ok), bd(ok), 'AbsTol', 1e-9);
end

function testRearWishboneLegsAtRealPivots(testCase)
% R1-S8: the rear lower wishbone's legs are the two REAL pivots (the
% axisPoint is the front one), and mirroring keeps them / the diff output
hpR = rearHardpoints();
P = wishboneLegPoints(hpR.lower);
verifyEqual(testCase, P(:, 1)', hpR.lower.legPoints(:, 1)');     % v6: the real measured 1395/1695 pivots
hpP = placeholderRearHardpoints(); PP = wishboneLegPoints(hpP.lower);
verifyEqual(testCase, PP(:, 1)', [1380 1680]);                       % placeholder fixture
hpRR = mirrorHardpoints(hpR);
verifyEqual(testCase, wishboneLegPoints(hpRR.lower), [P(:,1) -P(:,2) P(:,3)]);
verifyEqual(testCase, hpRR.driveshaft.inboardPoint(2), -hpR.driveshaft.inboardPoint(2));
Pu = wishboneLegPoints(hpR.upper);                     % spread along the axis
verifyEqual(testCase, norm(Pu(2,:) - Pu(1,:)), hpR.upper.legSpread, 'AbsTol', 1e-12);
end

function testRideFrequencyTyreInSeries(testCase)
vp = vehicleParams();
f0 = computeRideFrequency(10, 60);
f1 = computeRideFrequency(10, 60, vp.tireVerticalRate);
verifyLessThan(testCase, f1, f0);
verifyEqual(testCase, f1, f0 * sqrt(vp.tireVerticalRate / (10 + vp.tireVerticalRate)), 'RelTol', 1e-12);
end

function testLoadTransferWheelLiftRedistributes(testCase)
% R2-S5: with the front taking nearly all the roll stiffness, the inner
% front wheel lifts; the excess moment goes to the rear and the wheel
% loads still carry the whole m*ay*h
vp = vehicleParams(); ay = 1.9;
lt = computeLoadTransfer(vp, 40, 55, 3000, 10, ay);
verifyTrue(testCase, lt.innerFrontLifted);
verifyEqual(testCase, lt.innerFrontWheelN, 0, 'AbsTol', 1e-6);
M = (lt.outerFrontWheelN - lt.innerFrontWheelN)/2 * vp.trackFront + ...
    (lt.outerRearWheelN  - lt.innerRearWheelN)/2  * vp.trackRear;
verifyEqual(testCase, M, ay * vp.totalMass * 9.81 * vp.cgHeight, 'RelTol', 1e-9);
verifyFalse(testCase, lt.rollover);
end

function testFreshSolveRejectsFlippedAssembly(testCase)
% R2-S1: a fresh solve far from ride height must not accept a flipped
% upright (lower ball joint above the upper)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
for th = [40 60]
    [pose, flags] = solveCornerPose(hp, d, th, 0);
    if flags.converged
        verifyLessThan(testCase, pose.kingpinDir(3), 0);   % still pointing down (UBJ above LBJ)
    end
end
end

function testLateralSweepHitsSteerTargetAndRoll(testCase)
% R2-S2 / R3-S4 / R3-S5: the rack is refined at the actual rolled pose so
% the outer wheel reaches the fixed deg-per-g steer law, and the front
% axle's kinematic roll then matches the body roll (no twisted chassis)
% Uses the placeholder fixture: the v6 front corner only steers ~0.22 deg/mm
% of rack (about 9 deg at full 40 mm travel), so the fixed deg-per-g law
% is unreachable there - a design finding recorded in docs/CHANGELOG.md.
vp = vehicleParams();
cs = runLateralGSweep(placeholderFrontHardpoints(), placeholderRearHardpoints(), vp, [0 0.75 -1.5]);
ok = cs.convergedAll;
target = vp.steerOuterDegPerG * abs(cs.ayG);
verifyEqual(testCase, cs.steerOuterDeg(ok & target > 0), target(ok & target > 0), 'AbsTol', 0.05);
verifyEqual(testCase, cs.rollKinFrontDeg(ok), cs.rollAngleDeg(ok), 'AbsTol', 0.01);
% camber to ground: outside wheel = chassis camber + roll on the outer side
k = find(ok & cs.ayG < 0, 1);                          % left-hand turn: RIGHT side outer, phi < 0
verifyEqual(testCase, cs.camberGroundFR(k), computeCamberToe(cs.poseFR{k}.spinAxis, 'R') - cs.rollKinFrontDeg(k), 'AbsTol', 1e-12);
end

function testRollCamberCoefficient(testCase)
% R3-S2: camber to the ground in roll; a wheel rigid to the body would
% give coefficient 1, so a double wishbone with camber gain gives 0..1
r = runRollSweep(frontHardpoints(), linspace(-3, 3, 13), 0);
verifyGreaterThan(testCase, r.rollCamberCoeff, 0);
verifyLessThan(testCase, r.rollCamberCoeff, 1);
k = find(r.rollDeg > 0.5, 1);
verifyEqual(testCase, r.camberGroundL(k), r.camberChassisL(k) + r.rollDeg(k), 'AbsTol', 1e-12);
verifyEqual(testCase, r.camberGroundR(k), r.camberChassisR(k) - r.rollDeg(k), 'AbsTol', 1e-12);
end

function testRollSweepIsDirectionIndependent(testCase)
% R2-S3: the paired roll sweep also starts at ride height
a = runRollSweep(frontHardpoints(), linspace(-15, 15, 21), 0);
b = runRollSweep(frontHardpoints(), linspace(15, -15, 21), 0);
ok = ~isnan(a.rcHeight);
bh = fliplr(b.rcHeight);
verifyEqual(testCase, a.rcHeight(ok), bh(ok), 'AbsTol', 1e-9);
end

function testCamberIsExactOnSteeredWheels(testCase)
% R4-S1 (applied in the suite merge): camber is the wheel plane's
% inclination to the vertical, independent of steer. Build a spin axis by
% cambering [0 1 0] about X and then steering about Z; both angles must come
% back exactly, for both sides of the car.
for gam = [-3 -1.5 0 2]
    for del = [-25 -10 0 10 25]
        axL = (rotz(del) * rotx(gam) * [0; 1; 0])';
        [c, t] = computeCamberToe(axL, 'L');
        verifyEqual(testCase, c, -gam, 'AbsTol', 1e-10);        % +gam about X tips the top inboard on the left = negative (SAE) camber
        verifyEqual(testCase, abs(t), abs(del), 'AbsTol', 1e-10);
        axR = (rotz(-del) * rotx(-gam) * [0; -1; 0])';         % mirrored right wheel
        [cR, tR] = computeCamberToe(axR, 'R');
        verifyEqual(testCase, cR, c, 'AbsTol', 1e-10);
        verifyEqual(testCase, tR, t, 'AbsTol', 1e-10);
    end
end
end

function R = rotx(a)
R = [1 0 0; 0 cosd(a) -sind(a); 0 sind(a) cosd(a)];
end
function R = rotz(a)
R = [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
end
