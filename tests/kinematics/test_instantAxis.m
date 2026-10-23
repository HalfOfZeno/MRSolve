function tests = test_instantAxis
%TEST_INSTANTAXIS The instant-axis construction (14 Oct 2026): with a
% station, swingArmLine2D returns each arm plane's trace in the view plane
% through that station, so the two traces meet where the upright's instant
% axis (the intersection line of the two wishbone planes) pierces it; for
% an X-parallel axis it equals the former projected-velocity line; the roll
% centre and anti-geometry of the v6 corners move by millimetres / a few
% percent, the placeholder (X-parallel) corners not at all.
tests = functiontests(localfunctions);
end

function testXParallelAxisUnchanged(testCase)
% front view (depth = X): an X-parallel axis makes the arm plane contain X,
% so its trace is the old line through the ball joint; side view (depth =
% Y): the direction is the same (horizontal) and the point moves to the
% plane's height at the wheel's Y - which leaves the anti-geometry at 0 %
hp = placeholderFrontHardpoints(); d = deriveCornerGeometry(hp);
p = solveCornerPose(hp, d, 7, 0);
station = [p.wheelCenter(1), p.wheelCenter(2), p.wheelCenter(3) - hp.wheel.staticRadius];
arms = {hp.upper, p.UBJ; hp.lower, p.LBJ};
for k = 1:2
    arm = arms{k, 1}; bj = arms{k, 2};
    [p0, d0] = swingArmLine2D(arm.axisPoint, arm.axisDir, bj, [2 3]);
    [p1, d1] = swingArmLine2D(arm.axisPoint, arm.axisDir, bj, [2 3], station);
    verifyEqual(testCase, p1, p0, 'AbsTol', 1e-9); verifyEqual(testCase, d1, d0, 'AbsTol', 1e-12);
    [~, d0] = swingArmLine2D(arm.axisPoint, arm.axisDir, bj, [1 3]);
    [~, d1] = swingArmLine2D(arm.axisPoint, arm.axisDir, bj, [1 3], station);
    verifyEqual(testCase, d1, d0, 'AbsTol', 1e-12);
end
vp = vehicleParams();
verifyEqual(testCase, computeAntiGeometry(hp, p, vp, 'antiDiveFront'), 0, 'AbsTol', 1e-9);
end

function testTracesMeetOnTheInstantAxis(testCase)
% v6 front (tilted axes): the 2-D instant centre from the two traces must be
% the point where the 3-D intersection line of the two arm planes pierces
% the station's transverse plane
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
for th = [-10 0 10]
    [p, f] = solveCornerPose(hp, d, th, 0); verifyTrue(testCase, f.converged);
    station = [p.wheelCenter(1), p.wheelCenter(2), p.wheelCenter(3) - hp.wheel.staticRadius];
    nU = cross(hp.upper.axisDir, p.UBJ - hp.upper.axisPoint); nL = cross(hp.lower.axisDir, p.LBJ - hp.lower.axisPoint);
    % the instant axis: direction nU x nL, a point from the two plane equations + x = station(1)
    A = [nU; nL; 1 0 0]; b = [dot(nU, p.UBJ); dot(nL, p.LBJ); station(1)];
    P = (A \ b)';                                                  % the piercing point of the transverse plane
    [pU, dU] = swingArmLine2D(hp.upper.axisPoint, hp.upper.axisDir, p.UBJ, [2 3], station);
    [pL, dL] = swingArmLine2D(hp.lower.axisPoint, hp.lower.axisDir, p.LBJ, [2 3], station);
    ic = lineIntersect2D(pU, dU, pL, dL);
    verifyEqual(testCase, ic, P(2:3), 'AbsTol', 1e-6);
    % and the same in the side view through the wheel's Y
    A = [nU; nL; 0 1 0]; b = [dot(nU, p.UBJ); dot(nL, p.LBJ); station(2)]; P = (A \ b)';
    [pU, dU] = swingArmLine2D(hp.upper.axisPoint, hp.upper.axisDir, p.UBJ, [1 3], station);
    [pL, dL] = swingArmLine2D(hp.lower.axisPoint, hp.lower.axisDir, p.LBJ, [1 3], station);
    ic = lineIntersect2D(pU, dU, pL, dL);
    verifyEqual(testCase, ic, P([1 3]), 'AbsTol', 1e-6);
end
end

function testRankedAndSuiteAgreeOnRollCentreAndAnti(testCase)
% the ranked module's vectorised metrics and the suite's single-pose
% functions now share one construction: identical RC height, and anti-dive
% from the same instant centre
car = carDerive(carDefault()); rp = rankedParams(car); vp = carToVp(car);
[hpF, hpR] = carHardpoints(car);
for c = {hpF, hpR}
    hp = c{1}; d = deriveCornerGeometry(hp); corner = hpToCorner(hp, rp, hp.corner);
    th = [-10 -3 0 4 12];
    pose = solveCornerR(corner, deg2rad(th), 0); m = cornerMetricsR(corner, pose);
    for i = 1:numel(th)
        [p, f] = solveCornerPose(hp, d, th(i), 0); if ~f.converged, continue, end
        verifyEqual(testCase, m.rcHeight(i), computeRollCenterFV(hp, p), 'AbsTol', 1e-6);
    end
    p0 = solveCornerPose(hp, d, 0, 0);
    if strcmp(hp.corner, 'front')
        anti = 100 * m.svSlopeCP(3) * rp.wheelbase / rp.cgHeight * rp.frontBrakeBias;
        verifyEqual(testCase, anti, computeAntiGeometry(hp, p0, vp, 'antiDiveFront'), 'AbsTol', 1e-6);
    else
        anti = -100 * m.svSlopeWC(3) * rp.wheelbase / rp.cgHeight;
        verifyEqual(testCase, anti, computeAntiGeometry(hp, p0, vp, 'antiSquatRear'), 'AbsTol', 1e-6);
    end
end
end
