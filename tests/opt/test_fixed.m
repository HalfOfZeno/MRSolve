function tests = test_fixed
%TEST_FIXED "Hold these, optimize the rest" (16 Oct 2026): opts.fixed on
% every optimizer - the held parameters / hardpoints keep the car's values
% while the rest moves.
tests = functiontests(localfunctions);
end

function car = fixture()
persistent C
if isempty(C), C = carDerive(carDefault(), 'standard'); end
car = C;
end

function testSpecParsesEveryForm(testCase)
car = fixture();
F = fixedSpec({'setup.springRateFront_Npmm', 'tie.inner0', 'front:upper.axisPoint', 'tie.inner0(3)', 'lower.ballJoint0.y', 'upper.axisTilt', 'rear:rocker.p1', 'FIXED'}, car);
verifyTrue(testCase, any(strcmp(F.paths, 'setup.springRateFront_Npmm')));
verifyTrue(testCase, any(strcmp(F.paths, 'geometry.wheelbase_m')));          % FIXED-tagged registry rows
verifyEqual(testCase, numel(F.points), 5);
verifyEqual(testCase, F.points(2).corner, 'front'); verifyEqual(testCase, F.points(2).field, 'upper.axisPoint');
verifyEqual(testCase, F.points(3).coord, 3); verifyEqual(testCase, F.points(4).coord, 2);
verifyEqual(testCase, F.tilt, {'upper'});
% masks: suite names map onto the ranked names and back, coordinates and corners are honoured
fields = {'upper.ballJoint0', 'upper.axisPoint', 'lower.ballJoint0', 'lower.axisPoint', 'tie.outer0', 'tie.inner0'};
m = fixedMask(F, 'front', fields, 3, {'upper', 'lower'});
verifyEqual(testCase, m, logical([0 0 0  1 1 1  0 1 0  0 0 0  0 0 0  1 1 1  1 0]));
m = fixedMask(F, 'rear', fields, 3, {'upper', 'lower'});
verifyEqual(testCase, m, logical([0 0 0  0 0 0  0 1 0  0 0 0  0 0 0  1 1 1  1 0]));   % front:upper.axisPoint not held on the rear
ranked = {'upper.bj', 'upper.mf', 'upper.mr', 'lower.bj', 'lower.mf', 'lower.mr', 'tie.outer', 'tie.inner'};
m = fixedMask(F, 'front', ranked, 3);
verifyEqual(testCase, m, logical([0 0 0  1 1 1  1 1 1  0 1 0  0 0 0  0 0 0  0 0 0  1 1 1]));
[xr, lbr, ubr, expand] = reduceFixed(1:6, zeros(1, 6), 10 * ones(1, 6), logical([0 1 0 0 1 1]));
verifyEqual(testCase, xr, [1 3 4]); verifyEqual(testCase, numel(lbr), 3); verifyEqual(testCase, numel(ubr), 3);
verifyEqual(testCase, expand([10 30 40]), [10 2 30 40 5 6]);
end

function testCornerPsoHoldsPoints(testCase)
% tiny PSO budget; the held tie-rod inner point and the held lower
% ball-joint Z must come back exactly as the car has them
car = fixture(); [hpF0, ~] = carHardpoints(car);
o = struct('method', 'pso', 'freeAxisTilt', true, 'swarmSize', 6, 'swarmIters', 2, 'checkPackaging', false, 'rng', 3, ...
    'fixed', {{'tie.inner0', 'lower.ballJoint0(3)', 'upper.axisTilt'}});
[c2, r] = optimizeCorner(car, 'front', o);
hp = c2.geometry.hpFront;
verifyEqual(testCase, hp.tie.inner0(:)', hpF0.tie.inner0(:)', 'AbsTol', 1e-12);
verifyEqual(testCase, hp.lower.ballJoint0(3), hpF0.lower.ballJoint0(3), 'AbsTol', 1e-12);
verifyEqual(testCase, hp.upper.axisDir(:)' / norm(hp.upper.axisDir), hpF0.upper.axisDir(:)' / norm(hpF0.upper.axisDir), 'AbsTol', 1e-12);   % held tilt = unchanged upper axis direction
verifyTrue(testCase, isfield(r, 'hp'));
end

function testRankedHoldsPointsAtTheCarsValues(testCase)
% the generic seed's tie-rod inner point is replaced by the car's own and
% never moves; the other points leave the seed
car = fixture(); [hpF0, ~] = carHardpoints(car);
T = rankedTargets(car, ''); T.front.corner = T.front.corner(1);
ro = struct('nStarts', 4, 'targets', T, 'stages', 'corner', 'rng', 1, 'fixed', {{'tie.inner0'}}, 'jointPolish', false, ...
    'budget', struct('swarmSize', 12, 'swarmIters', 5, 'maxSwarms', 1, 'polishEvals', 150), 'progress', @(m) []);
[hp, r] = optimizeCornerRanked(car, 'front', ro);
verifyEqual(testCase, hp.tie.inner0(:)', hpF0.tie.inner0(:)', 'AbsTol', 1e-9);
verifyTrue(testCase, isfield(r, 'fixed') && numel(r.fixed.points) == 1);
verifyGreaterThan(testCase, norm(hp.upper.ballJoint0 - hpF0.upper.ballJoint0), 1);     % the free points did move off the car
verifyEqual(testCase, numel(r.history(1).x), 24);                                       % history carries the full vector
end

function testSetupDampersDrivelineHold(testCase)
car = fixture();
% setup: the held spring leaves the variable set
o = struct('vars', {{'setup.springRateFront_Npmm', 'setup.arbFront_NmPerDeg'}}, 'fixed', {{'setup.springRateFront_Npmm'}}, 'events', {{'Skidpad'}}, ...
    'method', 'patternsearch', 'maxEvals', 4, 'stability', 'off', 'snapSprings', false, 'seed', 2);
[c2, r] = optimizeSetup(car, o);
verifyEqual(testCase, r.vars, {'setup.arbFront_NmPerDeg'}); verifyEqual(testCase, r.held, {'setup.springRateFront_Npmm'});
verifyEqual(testCase, c2.setup.springRateFront_Npmm, car.setup.springRateFront_Npmm);
verifyError(testCase, @() optimizeSetup(car, struct('vars', {{'setup.arbFront_NmPerDeg'}}, 'fixed', {{'setup.arbFront_NmPerDeg'}})), 'optimizeSetup:allFixed');
% dampers: the held adjuster collapses its grid axis
[c3, rd] = tuneDampers(car, struct('lsClicks', [0 25], 'hsTurns', [0 4.3], 'fixed', {{'setup.damper.HSTurnsFromOpen'}}));
verifyEqual(testCase, size(rd.J), [1 2]);
verifyEqual(testCase, c3.setup.damper.HSTurnsFromOpen, car.setup.damper.HSTurnsFromOpen);
% driveline: both sprockets held -> the car is kept and only spec'd
[c4, rl] = optimizeDriveline(car, struct('events', {{'Acceleration'}}, 'V_grid', 0:2:45, ...
    'fixed', {{'powertrain.driveline.frontSprocketTeeth', 'powertrain.driveline.rearSprocketTeeth'}}));
verifyEqual(testCase, height(rl.ratioScan), 1);
verifyEqual(testCase, c4.powertrain.driveline.final_drive, car.powertrain.driveline.final_drive, 'AbsTol', 1e-9);
verifyEqual(testCase, rl.best.front, car.powertrain.driveline.frontSprocketTeeth);
% driveline: only the front held -> the rear is chosen
[c5, rl2] = optimizeDriveline(car, struct('events', {{'Acceleration'}}, 'V_grid', 0:2:45, 'nRatio', 3, 'rear', 44:4:56, ...
    'fixed', {{'powertrain.driveline.frontSprocketTeeth'}}));
verifyTrue(testCase, all(rl2.pairs.front == car.powertrain.driveline.frontSprocketTeeth));
verifyEqual(testCase, c5.powertrain.driveline.frontSprocketTeeth, car.powertrain.driveline.frontSprocketTeeth);
end

function testWholeCarPassesTheListDown(testCase)
car = fixture();
o = struct('stages', {{'setup', 'dampers'}}, 'quick', true, 'fixed', {{'setup.arbFront_NmPerDeg', 'setup.damper.LSClicksFromClosed', 'geometry.wheelbase_m'}}, ...
    'setup', struct('vars', {{'setup.arbFront_NmPerDeg', 'setup.brakeBiasFront'}}, 'maxEvals', 4, 'method', 'patternsearch', 'events', {{'Skidpad'}}, 'snapSprings', false), ...
    'dampers', struct('lsClicks', [0 25], 'hsTurns', [0 4.3]));
[c2, r] = optimizeCar(car, o);
verifyEqual(testCase, r.fixed.setup, {'setup.arbFront_NmPerDeg'});
verifyEqual(testCase, r.fixed.dampers, {'setup.damper.LSClicksFromClosed'});
verifyEqual(testCase, r.fixed.unused, {'geometry.wheelbase_m'});
verifyEqual(testCase, c2.setup.arbFront_NmPerDeg, car.setup.arbFront_NmPerDeg);
verifyEqual(testCase, c2.setup.damper.LSClicksFromClosed, car.setup.damper.LSClicksFromClosed);
verifyTrue(testCase, any(contains(r.report, 'held (opts.fixed)')));
end
