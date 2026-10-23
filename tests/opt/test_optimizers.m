function tests = test_optimizers
%TEST_OPTIMIZERS Phase 3: geometry objective terms (bump steer, steer
% authority), the setup optimizer, the damper tuner, the whole-car
% optimizer's robustness gate and the design report.
tests = functiontests(localfunctions);
end

function car = fixture()
persistent C
if isempty(C), C = carDerive(carDefault(), 'standard'); end
car = C;
end

function testGeometryObjectiveScoresBumpSteerAndSteer(testCase)
% the v6 front must be penalised for its bump steer and its steer authority;
% flattening the toe curve removes the bump-steer penalty
car = fixture(); vp = carToVp(car); [hpF, ~] = carHardpoints(car);
sw = car.derived.sweepFront;
[c1, d1] = computeCornerDesignTargets(sw, 'front', vp, struct('hp', hpF));
verifyTrue(testCase, d1.feasible);
verifyLessThan(testCase, d1.bumpSteerDegPerMm, -0.08);                  % v6: toe-in in bump, ~ -0.14 deg/mm
verifyGreaterThan(testCase, d1.scoreBumpSteer, 4);
verifyLessThan(testCase, d1.maxSteerOuterDeg, 12);                       % v6 rack: ~9 deg
verifyGreaterThan(testCase, d1.scoreSteer, 1);
sw2 = sw; sw2.toeDeg = zeros(size(sw.toeDeg));
[c2, d2] = computeCornerDesignTargets(sw2, 'front', vp, struct('hp', hpF));
verifyEqual(testCase, d2.scoreBumpSteer, 0);
verifyLessThan(testCase, c2, c1);
% the rear scores bump steer too (no steer-authority term)
[~, dR] = computeCornerDesignTargets(car.derived.sweepRear, 'rear', vp, struct());
verifyTrue(testCase, isfinite(dR.bumpSteerDegPerMm)); verifyEqual(testCase, dR.scoreSteer, 0);
end

function testSetupOptimizerImprovesOrKeeps(testCase)
car = fixture();
o = struct('vars', {{'setup.arbFront_NmPerDeg', 'setup.brakeBiasFront'}}, 'events', {{'Skidpad'}}, ...
    'method', 'patternsearch', 'maxEvals', 10, 'stability', 'off', 'snapSprings', false, 'seed', 2);
[c2, r] = optimizeSetup(car, o);
verifyLessThanOrEqual(testCase, r.J, r.J0 + 1e-9);
verifyTrue(testCase, all(r.x >= r.lb - 1e-9 & r.x <= r.ub + 1e-9));
verifyEqual(testCase, height(r.history), r.nEvals);
verifyTrue(testCase, r.rules.allPass);
verifyEqual(testCase, c2.setup.arbFront_NmPerDeg, r.x(1));
verifyEqual(testCase, c2.setup.brakeBiasFront, r.x(2));
verifyFalse(testCase, isfield(c2, 'derived'));                          % re-derives on next use
verifyTrue(testCase, r.accepted);
end

function testSetupOptimizerRejectsRuleBreakers(testCase)
% a brake bias that fails the T.3.1.2.c lock margin must never be the answer
car = fixture();
o = struct('vars', {{'setup.brakeBiasFront'}}, 'events', {{'Skidpad'}}, 'method', 'patternsearch', 'maxEvals', 8, ...
    'stability', 'off', 'snapSprings', false, 'lb', 0.45, 'ub', 0.80);
[c2, r] = optimizeSetup(car, o);
verifyTrue(testCase, r.rules.allPass);
verifyTrue(testCase, all(r.history.rulesOk(r.history.J < 50)));        % every non-penalised point passed the rules
verifyTrue(testCase, c2.setup.brakeBiasFront >= 0.45 && c2.setup.brakeBiasFront <= 0.80);
end

function testDamperTunerGrid(testCase)
car = fixture();
[c2, r] = tuneDampers(car, struct('lsClicks', [0 25], 'hsTurns', [0 4.3]));
verifyEqual(testCase, size(r.J), [2 2]);
verifyTrue(testCase, all(isfinite(r.J(:))));
verifyEqual(testCase, height(r.grid), 4);
verifyTrue(testCase, ismember(c2.setup.damper.LSClicksFromClosed, [0 25]));
verifyTrue(testCase, ismember(c2.setup.damper.HSTurnsFromOpen, [0 4.3]));
verifyEqual(testCase, r.best.score, min(r.J(:)));
end

function testWholeCarOptimizerGate(testCase)
% setup stage only with a tiny budget: the gate must return a logical
% verdict, a report and either the candidate or the original car
car = fixture();
o = struct('stages', {{'setup'}}, 'quick', true, 'setup', struct('vars', {{'setup.arbFront_NmPerDeg'}}, 'maxEvals', 6, 'method', 'patternsearch', 'events', {{'Skidpad'}}, 'snapSprings', false));
[c2, r] = optimizeCar(car, o);
verifyTrue(testCase, islogical(r.accepted));
verifyTrue(testCase, iscellstr(r.report) && numel(r.report) >= 2);
verifyTrue(testCase, isfield(r, 'before') && isfield(r, 'after'));
verifyTrue(testCase, all(isfinite(r.before.times)) && all(isfinite(r.after.times)));
if r.accepted, verifyEqual(testCase, c2.setup.arbFront_NmPerDeg, r.candidate.setup.arbFront_NmPerDeg);
else, verifyEqual(testCase, c2.setup.arbFront_NmPerDeg, car.setup.arbFront_NmPerDeg); end
end

function testDesignReportWritesMarkdownAndFigures(testCase)
car = fixture();
folder = fullfile(tempdir, ['simsuite_report_' char(datetime('now', 'Format', 'HHmmss'))]);
out = designReport(car, struct('folder', folder, 'stability', false, 'sweep', false));
verifyTrue(testCase, isfile(out.file));
txt = fileread(out.file);
verifyTrue(testCase, contains(txt, '## 1. Vehicle parameters') && contains(txt, '## 3. Dynamic events') && contains(txt, '## 4. Rules check'));
verifyTrue(testCase, contains(txt, 'Bump steer'));
for k = 1:numel(out.figures), verifyTrue(testCase, isfile(out.figures{k})); end
verifyGreaterThanOrEqual(testCase, numel(out.figures), 3);
end
