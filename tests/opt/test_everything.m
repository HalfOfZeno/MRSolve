function tests = test_everything
%TEST_EVERYTHING The whole-car design optimizer (24 Oct 2026):
% opt/designVariables.m (the catalogue) and opt/optimizeEverything.m (the
% stage chain under one fixed list and one robust objective), on small
% budgets - the direct stages (steering, brakes, aero) and the group hold.
tests = functiontests(localfunctions);
end

function car = fixture()
persistent C
if isempty(C), C = carDerive(carDefault(), 'standard'); end
car = C;
end

function testCatalogueResolvesOnTheCar(testCase)
car = fixture();
[T, V] = designVariables(car);
verifyTrue(testCase, istable(T));
verifyGreaterThanOrEqual(testCase, numel(unique(T.group)), 8);
for g = {'geometry', 'aero', 'mass', 'setup', 'dampers', 'driveline', 'brakes', 'steering'}
    verifyTrue(testCase, any(T.group == g{1}), ['group missing: ' g{1}]);
end
verifyEqual(testCase, height(T), numel(V));
% every path resolves on the car
for k = 1:numel(V)
    for p = 1:numel(V(k).path)
        v = getNested(car, V(k).path{p});
        verifyFalse(testCase, isempty(v), ['empty path: ' V(k).path{p}]);
    end
end
% the aero lift area is capped by the T.7 box, the rack travel by the 0.9-1.5 turn band
i = find(T.path == "aero.CL", 1); verifyNotEmpty(testCase, i);
verifyLessThanOrEqual(testCase, T.hi(i) * car.aero.A, 6);
verifyGreaterThan(testCase, T.hi(i), T.lo(i));
j = find(T.path == "steering.rackTravel_mm", 1);
verifyEqual(testCase, T.lo(j), 0.9 * car.steering.rackMmPerTurn, 'RelTol', 1e-9);
verifyEqual(testCase, T.hi(j), 1.5 * car.steering.rackMmPerTurn, 'RelTol', 1e-9);
verifyTrue(testCase, all(ismember(T.method, {'stage', 'direct', 'info'})));
end

function testSteeringAndBrakesStages(testCase)
% the two direct stages the lap sim cannot see: judged by the hairpin /
% effort and by the T.3.1.2.c margins; fixed layouts (robust.n = 0), quick
car = fixture();
o = struct('stages', {{'steering', 'brakes'}}, 'quick', true, 'robust', struct('n', 0), 'stability', 'off');
[c2, R] = optimizeEverything(car, o);
verifyEqual(testCase, height(R.stages), 2);
verifyEqual(testCase, cellstr(R.stages.stage)', {'steering', 'brakes'});
verifyLessThan(testCase, R.time_s, 180);                    % budget: well under 3 minutes on the quick path
rep = checkRules(c2);
verifyTrue(testCase, rep.allPass);
turns = c2.steering.rackTravel_mm / c2.steering.rackMmPerTurn;
verifyGreaterThanOrEqual(testCase, turns, 0.9 - 1e-9); verifyLessThanOrEqual(testCase, turns, 1.5 + 1e-9);
verifyTrue(testCase, isfield(R.detail, 'steering') && isfield(R.detail, 'brakes'));
verifyTrue(testCase, ~isfield(R.detail.brakes, 'scan') || istable(R.detail.brakes.scan));
if R.stages.accepted(2)
    verifyTrue(testCase, all(R.detail.brakes.margins >= 5));
end
verifyTrue(testCase, iscellstr(R.report) && any(contains(R.report, 'baseline')));
verifyTrue(testCase, istable(R.variables) && any(R.variables.Properties.VariableNames == "value0"));
end

function testAeroStageStaysInTheBoxAndOnTheDragRule(testCase)
car = fixture();
o = struct('stages', {{'aero'}}, 'quick', true, 'robust', struct('n', 0), 'aeroEvals', 6, 'stability', 'off');
[c2, R] = optimizeEverything(car, o);
verifyEqual(testCase, height(R.stages), 1);
S = R.detail.aero;
box = S.box;
A = c2.aero.A;
verifyGreaterThanOrEqual(testCase, S.ClA, box.ClA_min - 1e-9);
verifyLessThanOrEqual(testCase, S.ClA, box.ClA_max + 1e-9);
verifyEqual(testCase, S.CdA, box.CdA_body + S.ClA / box.LD, 'AbsTol', 1e-9);
verifyLessThanOrEqual(testCase, S.nEvals, 6 + 2 * numel(S.x) + 1);   % patternsearch finishes the poll it is in before it checks the budget
if R.stages.accepted(1)
    verifyEqual(testCase, c2.aero.CL * A, S.ClA, 'AbsTol', 1e-9);
    verifyEqual(testCase, c2.aero.CD * A, S.CdA, 'AbsTol', 1e-9);
    % the flat map carries the chosen constants so aeroMap returns them
    [ClA, CdA] = aeroMap(c2.aero, c2.aero.rideHeightFront_mm, c2.aero.rideHeightRear_mm);
    da = c2.aero.rearWing.angle_deg - c2.aero.rearWing.ref_deg;
    verifyEqual(testCase, ClA, S.ClA + c2.aero.rearWing.dClA_per_deg * da, 'AbsTol', 1e-9);
    verifyEqual(testCase, CdA, S.CdA + c2.aero.rearWing.dCdA_per_deg * da, 'AbsTol', 1e-9);
else
    verifyEqual(testCase, c2.aero.CL, car.aero.CL);        % kept the car
end
end

function testGroupHoldSkipsTheStage(testCase)
car = fixture();
o = struct('stages', {{'aero'}}, 'quick', true, 'robust', struct('n', 0), 'aeroEvals', 6, 'stability', 'off', 'fixed', {{'aero'}});
[c2, R] = optimizeEverything(car, o);
verifyEqual(testCase, height(R.stages), 1);
verifyFalse(testCase, R.stages.accepted(1));
verifyTrue(testCase, contains(R.stages.note{1}, 'held'));
verifyEqual(testCase, c2.aero.CL, car.aero.CL);
verifyEqual(testCase, R.fixed.groups, {'aero'});
verifyTrue(testCase, any(contains(R.report, 'held (opts.fixed)')));
end

function testDimensionsStageResizesTheCar(testCase)
% 25 Oct 2026 (gap 2): wheelbase / track as design variables. Quick grid on
% the fixed layouts; the translated v6 geometry must keep its kinematics
% solvable and the rule gates must drop the illegal combinations.
car = fixture();
% massPerWheelbase NEGATIVE (-50 kg/m) so the longer car is lighter and the
% stage must accept 1.60 - this test checks the resize mechanics, not the
% design answer (on the real cost the shortest legal wheelbase wins on mass)
[c2, R] = optimizeEverything(car, struct('stages', {{'dimensions'}}, 'quick', true, 'robust', struct('n', 0), ...
    'wheelbaseGrid', [1.50 1.60], 'trackFrontGrid', [1.20], 'slalom', false, 'massPerWheelbase_kgPerM', -50));
S = R.detail.dimensions;
verifyEqual(testCase, height(S.grid), 2);
verifyFalse(testCase, S.grid.rulesOk(S.grid.wheelbase_m == 1.50));          % V.1.2
verifyTrue(testCase, S.grid.rulesOk(S.grid.wheelbase_m == 1.60));
verifyEqual(testCase, c2.geometry.wheelbase_m, 1.60, 'AbsTol', 1e-9);
verifyEqual(testCase, c2.geometry.hpRear.wheel.center0(1), car.geometry.hpRear.wheel.center0(1) + (1600 - car.geometry.wheelbase_m * 1000), 'AbsTol', 1e-9);   % the rear corner moved with it (v6 wheel centres carry a 40 mm datum offset)
verifyEqual(testCase, c2.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpRear.lower.ballJoint0(1), 1600 - car.geometry.wheelbase_m * 1000, 'AbsTol', 1e-9);
verifyEqual(testCase, c2.geometry.hpFront.lower.axisPoint, car.geometry.hpFront.lower.axisPoint, 'AbsTol', 1e-9);   % inboard front points untouched
w = c2.mass.components(strcmp({c2.mass.components.corner}, 'RL'));
verifyEqual(testCase, w.x_mm, 1600, 'AbsTol', 1e-9);   % the wheel row sits at x = wheelbase (mr001PlaceWheels: the geometry INPUT, origin under the front axle); the v6 hardpoints' own 40 mm datum offset is theirs
end

function testTransientGateAcceptsTheSameCar(testCase)
% 25 Oct 2026 (gap 3): the gate scores a car on the 7-DOF manoeuvres and
% accepts a change that did not get worse; the same car twice must pass,
% and the cache must serve the second scorecard.
car = fixture();
cache = containers.Map('KeyType', 'char', 'ValueType', 'any');
t0 = tic; [ok, why, T] = transientGate(car, car, struct('quick', true, 'cache', cache)); t1 = toc(t0);
verifyTrue(testCase, ok, why);
verifyEqual(testCase, height(T), 2);
verifyEqual(testCase, double(cache.Count), 1);                                       % identical cars share one scorecard
verifyTrue(testCase, isfinite(T.overshoot_pct(1)));
t0 = tic; transientGate(car, car, struct('quick', true, 'cache', cache)); t2 = toc(t0);
verifyLessThan(testCase, t2, 0.2 * t1);                                      % served from the cache
end
