function tests = test_ranked
%TEST_RANKED The ranked (lexicographic) corner optimizer module, opt/ranked/
% (8 Oct 2026): its vectorised solver must agree with the suite's solver on
% the suite's own hardpoints, the corner <-> hardpoint conversion must round
% trip, the targets must come out in the documented order, and a short-
% budget run must improve the first stage from the generic seed under the
% hard constraints.
tests = functiontests(localfunctions);
end

function s = fixture()
persistent S
if isempty(S)
    S.car = carDerive(carDefault());
    S.rp = rankedParams(S.car);
    [S.hpF, S.hpR] = carHardpoints(S.car);
end
s = S;
end

function testSolverMatchesSuiteSolver(testCase)
s = fixture();
for c = {s.hpF, s.hpR}
    hp = c{1}; d = deriveCornerGeometry(hp);
    corner = hpToCorner(hp, s.rp, hp.corner);
    thetas = [-12 -5 0 5 12];
    for rack = [0 -10 10]
        if ~strcmpi(hp.corner, 'front') && rack ~= 0, continue, end
        pose = solveCornerR(corner, deg2rad(thetas), rack);
        for i = 1:numel(thetas)
            [p, f] = solveCornerPose(hp, d, thetas(i), rack);
            if ~f.converged, continue, end
            verifyTrue(testCase, pose.valid(i));
            verifyEqual(testCase, pose.UBJ(i, :), p.UBJ(:)', 'AbsTol', 1e-6);
            verifyEqual(testCase, pose.LBJ(i, :), p.LBJ(:)', 'AbsTol', 1e-6);
            verifyEqual(testCase, pose.TRO(i, :), p.TRO(:)', 'AbsTol', 1e-6);
            verifyEqual(testCase, pose.WC(i, :), p.wheelCenter(:)', 'AbsTol', 1e-6);
            verifyEqual(testCase, pose.spin(i, :), p.spinAxis(:)', 'AbsTol', 1e-8);
            [~, L, ok] = solveBellcrank(hp, d, getPushrodInboardPoint(hp, p));
            if ok, verifyEqual(testCase, pose.damperLength(i), L, 'AbsTol', 1e-6); end
        end
    end
end
end

function testMetricsAgreeWithTheSuiteSweep(testCase)
% camber / toe (sign flipped: ranked toe-in positive) / caster / KPI /
% scrub / trail / RC height at ride from the ranked metrics vs the suite's
% sweep on the same v6 corner
s = fixture();
hp = s.hpF; d = deriveCornerGeometry(hp);
corner = hpToCorner(hp, s.rp, 'front');
pose = solveTravelR(corner, [-20 0 20], 0);
m = cornerMetricsR(corner, pose);
sw = runCornerSweep(hp, d, linspace(-25, 25, 101), 0);
ok = sw.converged;
at = @(f, z) interp1(sw.wheelTravel(ok), sw.(f)(ok), z, 'linear');
for i = 1:3
    z = m.travel(i);
    verifyEqual(testCase, z, pose.targetTravel(i), 'AbsTol', 1e-2);           % travel is interpolated on a 0.25 deg grid
    verifyEqual(testCase, m.camber(i), at('camberDeg', z), 'AbsTol', 0.02);
    verifyEqual(testCase, m.toe(i), -at('toeDeg', z), 'AbsTol', 0.02);
    verifyEqual(testCase, m.rcHeight(i), at('rcHeight', z), 'AbsTol', 0.2);    % same construction since 14 Oct 2026; 0.2 mm = the sweep interpolation
    verifyEqual(testCase, m.scrub(i), at('scrubRadius', z), 'AbsTol', 0.5);
    verifyEqual(testCase, m.trail(i), at('casterTrail', z), 'AbsTol', 0.5);
end
p0 = solveCornerPose(hp, d, 0, 0);
[casterS, kpiS] = computeCasterKPI(p0.kingpinDir, hp.side);
verifyEqual(testCase, m.caster(2), casterS, 'AbsTol', 0.05);
verifyEqual(testCase, m.kpi(2), kpiS, 'AbsTol', 0.05);
end

function testCornerHardpointRoundTrip(testCase)
s = fixture();
for c = {s.hpF, s.hpR}
    hp = c{1};
    hp2 = cornerToHp(hpToCorner(hp, s.rp, hp.corner), hp);
    d1 = deriveCornerGeometry(hp); d2 = deriveCornerGeometry(hp2);
    th = linspace(-20, 20, 21);
    s1 = runCornerSweep(hp, d1, th, 0); s2 = runCornerSweep(hp2, d2, th, 0);
    ok = s1.converged & s2.converged;
    verifyGreaterThan(testCase, nnz(ok), 15);
    for f = {'camberDeg', 'toeDeg', 'rcHeight', 'damperLength', 'wheelTravel'}
        verifyEqual(testCase, s2.(f{1})(ok), s1.(f{1})(ok), 'AbsTol', 1e-6, f{1});
    end
    verifyEqual(testCase, hp2.side, hp.side); verifyEqual(testCase, hp2.corner, hp.corner);
    verifyTrue(testCase, isfield(hp2, 'compliance') == isfield(hp, 'compliance'));
end
end

function testSeedAndEvaluationAreFinite(testCase)
s = fixture();
for axle = {'front', 'rear'}
    c = seedCornerR(s.rp, axle{1});
    [d, g] = evaluateCornerR(c, s.rp);
    verifyTrue(testCase, all(isfinite(g)));
    for f = {'rcHeight', 'rcMigration', 'rollCamber', 'bumpSteer', 'heaveCamber', 'caster', 'kpi', 'scrub', 'trail', 'anti', 'kingpinLength', 'tyreClearance', 'groundClearance'}
        verifyTrue(testCase, all(isfinite(d.(f{1}))), f{1});
    end
    verifyGreaterThan(testCase, d.kingpinLength, s.rp.kingpinLengthMin - 1);
    if strcmp(axle{1}, 'front'), verifyTrue(testCase, isfinite(d.ackermann) && isfinite(d.outerLock)); end
    % the generic actuation on top of it
    [x, lb, ub, unpack] = rankedActuationVariables(c, s.rp);
    verifyTrue(testCase, all(x >= lb & x <= ub));
    [a, ga] = evaluateActuationR(unpack(x), s.rp);
    verifyTrue(testCase, isfinite(a.motionRatio) && all(isfinite(ga)));
end
end

function testTargetsOrderAndSpringSetup(testCase)
s = fixture();
[T, src] = rankedTargets(s.car, '');
verifyEqual(testCase, src, 'default');
names = {T.front.corner.metric};
verifyEqual(testCase, names(1:5), {'rollCamber', 'rcHeight', 'bumpSteer', 'rcMigration', 'anti'});
verifyEqual(testCase, names(6:end), {'kpi', 'scrub', 'caster', 'trail', 'ackermann'});
% 24 Oct 2026 decision: the rear toe link is designed FIRST (car.design.rearBumpSteerFirst)
verifyEqual(testCase, {T.rear.corner.metric}, {'bumpSteer', 'rollCamber', 'rcHeight', 'rcMigration', 'anti', 'kpi', 'scrub'});
c2 = s.car; c2.design.rearBumpSteerFirst = false;
T2 = rankedTargets(c2, '');
verifyEqual(testCase, {T2.rear.corner.metric}, {'rollCamber', 'rcHeight', 'bumpSteer', 'rcMigration', 'anti', 'kpi', 'scrub'});
verifyEqual(testCase, {T.front.actuation.metric}, {'motionRatio', 'progression'});
mr = T.front.actuation(1).target;
verifyTrue(testCase, mr > 0.3 && mr <= 0.99);
% stage errors
d = struct('kpi', 10, 'rollCamber', 0.6, 'bumpSteer', 0.05);
verifyEqual(testCase, stageError(d, T.front.corner(find(strcmp(names, 'kpi')))), 2);
verifyEqual(testCase, stageError(d, T.front.corner(1)), 0.6);
verifyEqual(testCase, stageError(d, T.front.corner(3)), 0.05);
% springs: the catalogue step nearest the ride-frequency target
sp = springSetupR(s.rp, 'front', mr);                    % at the actuation target's motion ratio the lightest spring gives the target frequency
verifyTrue(testCase, any(sp.springLbIn == s.rp.springRatesLbIn));
verifyEqual(testCase, sp.springLbIn, min(s.rp.springRatesLbIn));
verifyEqual(testCase, sp.rideFreq, s.rp.targetRideFreqHz(1), 'RelTol', 0.05);
rs = rollSetupR(s.rp, [0.8 0.9], [30 60], 0.56, 0.8);
verifyEqual(testCase, rs.lltd, 0.56, 'AbsTol', 1e-9);
verifyLessThan(testCase, rs.rollGradient, 0.8 + 1e-9);
% a ranking file reorders the first two stages and sets the RC band
rk = fakeRanking();
f = [tempname '.mat']; ranking = rk; save(f, 'ranking');
T2 = rankedTargets(s.car, f); delete(f);
verifyEqual(testCase, {T2.front.corner(1:2).metric}, {'rcHeight', 'rollCamber'});
verifyEqual(testCase, T2.front.corner(1).target, [25 50]);   % the fake ranking's [10 60] clamped into kinematicTargets' front band (29fefb5)
% the roll-camber tolerance is a quarter point at the sweep's exchange rate
% (fake sweep: 1 point per 0.6 of coefficient -> 0.15), the point-valued
% stages are the ones the joint polish holds (16 Oct 2026)
verifyEqual(testCase, T2.front.corner(2).tol, 0.15, 'AbsTol', 1e-9);
verifyEqual(testCase, T.front.corner(1).tol, 0.01);
verifyTrue(testCase, T2.front.corner(1).hold && T2.front.corner(2).hold && ~any([T2.front.corner(3:end).hold]));
end

function testJointPolishTradesTheKinematicTargets(testCase)
% three front stages at a tiny budget, with and without the polish: the
% polish never increases the sum of scaled errors, keeps the held stage
% (roll camber) within its achieved error + tolerance, and adds one history
% point after the stages
s = fixture();
T = rankedTargets(s.car, ''); T.front.corner = T.front.corner([1 3 6]);     % rollCamber (held), bumpSteer, kpi
b = struct('swarmSize', 12, 'swarmIters', 5, 'maxSwarms', 1, 'polishEvals', 200);
o = struct('nStarts', 4, 'targets', T, 'stages', 'corner', 'rng', 1, 'budget', b, 'progress', @(m) []);
[~, r0] = optimizeCornerRanked(s.car, 'front', setfield(o, 'jointPolish', false));
[~, r1] = optimizeCornerRanked(s.car, 'front', o);
verifyEqual(testCase, numel(r0.history), 3); verifyEqual(testCase, numel(r1.history), 4);
verifyTrue(testCase, isfield(r1, 'polishInfo') && r1.polishInfo.J <= r1.polishInfo.J0 + 1e-9);
tol = T.front.corner(1).tol;
verifyLessThanOrEqual(testCase, r1.metrics.rollCamber, r1.history(1).metrics.rollCamber + tol + 1e-9);
verifyEqual(testCase, r1.cornerStages(2).value, r1.metrics.bumpSteer, 'AbsTol', 1e-9);  % stage values re-read at the polished design
verifyTrue(testCase, r1.feasible);
end

function testShortRankedRunImprovesTheFirstStage(testCase)
% a tiny budget: two front stages, 4 starts, one 20-particle swarm per
% stage; the result must be feasible and the roll-camber coefficient must
% not be worse than at the seed (the stage either improves it or keeps it)
s = fixture();
T = rankedTargets(s.car, '');
T.front.corner = T.front.corner(1:2);
opts = struct('nStarts', 4, 'targets', T, 'stages', 'corner', 'rng', 1, 'jointPolish', false, ...
    'budget', struct('swarmSize', 20, 'swarmIters', 10, 'maxSwarms', 1, 'polishEvals', 300), 'progress', @(m) []);
[hp, r] = optimizeCornerRanked(s.car, 'front', opts);
verifyEqual(testCase, numel(r.cornerStages), 2);
verifyEqual(testCase, numel(r.history), 2);
verifyTrue(testCase, isfield(hp, 'upper') && isfield(hp.upper, 'legPoints'));
% the generic seed violates two hard constraints (tyre clearance, tie-rod
% inner inside the cockpit zone); even this budget must find a feasible
% design, and stage 2 must hold stage 1 within its tolerance
verifyTrue(testCase, r.feasible);
verifyEqual(testCase, r.cornerStages(1).value, r.metrics.rollCamber, 'AbsTol', 1e-9);
verifyLessThanOrEqual(testCase, r.metrics.rollCamber, r.history(1).metrics.rollCamber + T.front.corner(1).tol + 1e-9);
verifyLessThan(testCase, r.metrics.rollCamber, 1);
% the hardpoints it returns solve with the suite's solver at ride
d = deriveCornerGeometry(hp);
[~, f] = solveCornerPose(hp, d, 0, 0);
verifyTrue(testCase, f.converged);
end

function testOptimizeCornerRankedHook(testCase)
% optimizeCorner(..., 'method', 'ranked') returns the usual result fields
% plus .ranked, on a minimal budget
s = fixture();
T = rankedTargets(s.car, ''); T.rear.corner = T.rear.corner(1); T.rear.actuation = T.rear.actuation(1);
ro = struct('nStarts', 4, 'targets', T, 'rng', 2, 'budget', struct('swarmSize', 12, 'swarmIters', 6, 'maxSwarms', 1, 'polishEvals', 200));
[carOut, res] = optimizeCorner(s.car, 'rear', struct('method', 'ranked', 'ranked', ro));
verifyTrue(testCase, isfield(res, 'ranked'));
verifyTrue(testCase, isfield(res.diag, 'bumpSteerDegPerMm'));
verifyTrue(testCase, isfield(res.rules, 'allPass'));
verifyTrue(testCase, isfield(carOut, 'derived'));
verifyEqual(testCase, carOut.geometry.hpRear.upper.ballJoint0, res.hp.upper.ballJoint0);
verifyTrue(testCase, isfield(res.ranked.actuation, 'motionRatio'));
end

function ranking = fakeRanking()
sweepRc = table([0 0.01 0.03 0.06 0.075]', 0.5*ones(5,1), [9.0 10.1 10.2 10.1 9.0]', [9 10 10 10 9]', 'VariableNames', {'Value', 'BestLLTD', 'Points', 'PointsFixedLLTD'});
sweepCam = table([0.3 0.9]', 0.5*ones(2,1), [5 4]', [5 4]', 'VariableNames', {'Value', 'BestLLTD', 'Points', 'PointsFixedLLTD'});
Q = {'Roll centre height, front (m)'; 'Roll camber coefficient, front'; 'Roll centre height, rear (m)'; 'Roll camber coefficient, rear'};
F = {'roll_center_height_front_m'; 'roll_camber_coeff_front'; 'roll_center_height_rear_m'; 'roll_camber_coeff_rear'};
ranking = table(Q, F, [0.03 0.3 0.05 0.3]', [1.2 1.0 0.9 1.1]', zeros(4,1), zeros(4,1), zeros(4,1), [1.2 1.0 0.9 1.1]', {sweepRc; sweepCam; sweepRc; sweepCam}, ...
    'VariableNames', {'Quantity', 'LTSField', 'Optimum', 'PointsAtStake', 'Skidpad', 'Autocross', 'Endurance', 'PointsAtStakeFixedLLTD', 'Sweep'});
end

function testSteerSenseFollowsTheArm(testCase)
% 17 Nov 2026 (ledger L-S7-steerSense): the lock rows follow the steering arm. With zero caster the plane X = X_kingpin
% is a mirror plane of the steer kinematics at zero travel (the upright's rotation R(theta) about the kingpin axis maps
% to R(-theta)), so mirroring the tie-rod points in X turns a front-steer arm into a rear-steer arm with toe(rack) ->
% -toe(rack): the sense flips and the outer and inner locks swap (the X mirror also flips the Ackermann sense).
s = fixture();
c = hpToCorner(s.hpF, s.rp, 'front');
c.upper.bj(1) = c.lower.bj(1); kx = c.lower.bj(1);                     % zero caster: the kingpin axis lies in X = kx
cF = c; cF.tie.outer = [kx - 85, c.lower.bj(2) - 15, c.wheel.center(3) + 60];   % front steer, arm 85 mm ahead
cF.tie.inner = [kx - 85, 160, c.wheel.center(3) + 60];
cR = cF; cR.tie.outer(1) = 2 * kx - cF.tie.outer(1); cR.tie.inner(1) = 2 * kx - cF.tie.inner(1);   % its rear-steer mirror
dF = evaluateCornerR(cF, s.rp); dR = evaluateCornerR(cR, s.rp);
verifyEqual(testCase, dF.steerSense, -1);
verifyEqual(testCase, dR.steerSense, 1);
verifyGreaterThan(testCase, dF.outerLock, 0);                          % a front-steer corner no longer reads a negative lock
verifyEqual(testCase, dR.outerLock, dF.innerLock, 'AbsTol', 1e-6);
verifyEqual(testCase, dR.innerLock, dF.outerLock, 'AbsTol', 1e-6);
end

function testRearSteerLockRowsUnchanged(testCase)
% a rear-steer corner (the default car) keeps the pre-17 Nov definition: outer = toe at the rack's +Y end, inner = -toe at -Y
s = fixture();
c = hpToCorner(s.hpF, s.rp, 'front');
d = evaluateCornerR(c, s.rp);
rack = linspace(-s.rp.rackTravel/2, s.rp.rackTravel/2, 9);
steer = solveTravelR(c, [s.rp.travelDesign(1); 0; s.rp.travelDesign(2)], rack);
ms = cornerMetricsR(c, steer); toe = ms.toe(steer.targetTravel == 0);
verifyEqual(testCase, d.steerSense, 1);
verifyEqual(testCase, d.outerLock, toe(end), 'AbsTol', 1e-9);
verifyEqual(testCase, d.innerLock, -toe(1), 'AbsTol', 1e-9);
end
