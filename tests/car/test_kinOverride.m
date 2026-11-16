function tests = test_kinOverride
%TEST_KINOVERRIDE car.kinOverride (car/applyKinOverride.m, applied by carDerive after its cache, 16 Nov 2026): the corner
% quantities ranking v2 prices on the scorer are set to their targets on car.derived without touching the linkage.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
car = buildCar('MR002G'); tc.TestData.car = car; tc.TestData.d0 = carDerive(car).derived;
end

function testRollCamberTargetHitsBothCurveFamilies(tc)
c = tc.TestData.car; c.kinOverride = struct('rollCamberCoeff', [0.40 NaN]);
d = carDerive(c).derived; d0 = tc.TestData.d0; [hpF, ~] = carHardpoints(c); t = 2 * abs(hpF.wheel.center0(2));
tcF = d.travelCurves.front; near = abs(tcF.travel_mm) <= 10; p = polyfit(tcF.travel_mm(near), tcF.camber_deg(near), 1);
tc.verifyEqual(1 + p(1) * t / 2 * pi / 180, 0.40, 'AbsTol', 2e-3, 'the travel-curve camber gain gives the target (Milliken: body roll + gain x travel)');
r = d.rollCurves.rollF; pr = polyfit(r(r <= 1.2), d.rollCurves.camberOuterF(r <= 1.2), 1);
tc.verifyEqual(pr(1), 0.40, 'AbsTol', 1e-2, 'the roll curves (outer wheel, camber to ground) follow');
tc.verifyEqual(d.rollCamberCoeffFront, 0.40); tc.verifyEqual(d.rollCamberCoeffRear, d0.rollCamberCoeffRear, 'NaN keeps the rear');
tc.verifyEqual(d.travelCurves.rear.camber_deg, d0.travelCurves.rear.camber_deg);
end

function testRcHeightAndAntiTargets(tc)
c = tc.TestData.car; c.kinOverride = struct('rcHeight_m', [NaN 0.07], 'antiDive', 0.10, 'antiSquat', 0.40);
d = carDerive(c).derived; d0 = tc.TestData.d0;
tc.verifyEqual(interp1(d.rollCurves.rollR, d.rollCurves.rcHeightR_mm, 0, 'linear', 'extrap'), 70, 'AbsTol', 1e-9);
tc.verifyEqual(diff(d.rollCurves.rcHeightR_mm), diff(d0.rollCurves.rcHeightR_mm), 'AbsTol', 1e-9, 'migration shape kept');
tc.verifyEqual(d.rcHeightRear_m, 0.07); tc.verifyEqual(d.rcHeightFront_m, d0.rcHeightFront_m);
tc.verifyEqual([d.antiDiveFront_pct d.antiSquatRear_pct], [10 40], 'AbsTol', 1e-12);
end

function testIdempotentAndCacheClean(tc)
c = tc.TestData.car; c.kinOverride = struct('rollCamberCoeff', [0.5 0.6], 'rcHeight_m', [0.03 0.05]);
c1 = carDerive(c); c2 = carDerive(c1);          % second call: early return on the key, override re-applied
tc.verifyEqual(c2.derived.travelCurves.front.camber_deg, c1.derived.travelCurves.front.camber_deg, 'AbsTol', 1e-12);
tc.verifyEqual(c2.derived.rollCurves.camberOuterR, c1.derived.rollCurves.camberOuterR, 'AbsTol', 1e-12);
d = carDerive(tc.TestData.car).derived;          % the plain car: the cache holds no override
tc.verifyEqual(d.rollCamberCoeffFront, tc.TestData.d0.rollCamberCoeffFront);
tc.verifyFalse(isfield(d, 'kinOverride'));
end
