function tests = test_viz_ranked
%TEST_VIZ_RANKED The 8 Oct 2026 visualizations: the shaded design render
% (+ its four exported views), the steering chart, the ranked-optimizer
% stage chart, the ranking chart and the dashboard's trail tile all draw
% without error on the suite's default car (hidden figures), and the
% ranking study runs end to end on a tiny budget.
tests = functiontests(localfunctions);
end

function fig = hiddenFigure(testCase)
fig = figure('Visible', 'off');
testCase.addTeardown(@() close(fig));
end

function testRenderDrawsAllViews(testCase)
car = carDerive(carDefault());
fig = hiddenFigure(testCase); ax = axes(fig);
for v = {'iso', 'front', 'side', 'top'}
    H = vizRenderDesign(ax, car, struct('view', v{1}, 'theme', 'dark'));
    verifyGreaterThan(testCase, numel(findall(ax, 'Type', 'surface')), 40);   % tubes, balls, wheels
    verifyTrue(testCase, isfield(H, 'views'));
end
% a ranked corner struct pair draws too (generic seeds)
rp = rankedParams(car);
c = struct('front', seedCornerR(rp, 'front'), 'rear', seedCornerR(rp, 'rear'));
for a = {'front', 'rear'}
    [x, ~, ~, unpack] = rankedActuationVariables(c.(a{1}), rp); c.(a{1}) = unpack(x);   % a generic pushrod / rocker / damper
end
vizRenderDesign(ax, car, struct('corners', c, 'theme', 'light'));
verifyGreaterThan(testCase, numel(findall(ax, 'Type', 'surface')), 40);
end

function testRenderViewsWritePngs(testCase)
car = carDerive(carDefault());
folder = fullfile(tempname); testCase.addTeardown(@() rmdir(folder, 's'));
files = vizRenderViews(car, folder, struct('resolution', 60));
verifyEqual(testCase, numel(files), 4);
for k = 1:4, verifyTrue(testCase, isfile(files{k}), files{k}); end
end

function testSteerSweepChart(testCase)
car = carDerive(carDefault());
fig = hiddenFigure(testCase); ax = axes(fig);
H = vizSteerSweep(ax, car);
verifyTrue(testCase, isfield(H, 'sweep') && any(H.sweep.converged));
verifyGreaterThan(testCase, numel(findall(ax, 'Type', 'line')), 2);
verifyTrue(testCase, contains(ax.Title.String, 'Ackermann'));
end

function testStagesChart(testCase)
car = carDerive(carDefault());
T = rankedTargets(car, '');
st = T.front.corner(1:3);
vals = [0.62 0.55 0.56; 30 35 36; 0.3 0.25 0.015];                % value after each of 3 stages
hist = struct('metrics', {}, 'x', {});
for k = 1:3
    m = struct('rollCamber', vals(1, k), 'rcHeight', vals(2, k), 'bumpSteer', vals(3, k));
    hist(k) = struct('metrics', m, 'x', zeros(1, 24));
end
rep = struct('metric', {}, 'value', {}, 'error', {}, 'target', {}, 'type', {}, 'tol', {});
for k = 1:3
    rep(k) = struct('metric', st(k).metric, 'value', vals(k, 3), 'error', stageError(hist(3).metrics, st(k)), 'target', st(k).target, 'type', st(k).type, 'tol', st(k).tol);
end
ranked = struct('cornerStages', rep, 'actuationStages', rep([]), 'history', hist, 'feasible', true, 'gMax', -1);
fig = hiddenFigure(testCase);
H = vizStages(fig, ranked);
verifyEqual(testCase, numel(H.ax), 4);                            % 3 stages + the summary tile
end

function testRankingChartAndDashboardTrail(testCase)
sweep = table([0 0.05]', [0.5 0.5]', [10 9]', [10 8]', 'VariableNames', {'Value', 'BestLLTD', 'Points', 'PointsFixedLLTD'});
ranking = table({'A'; 'B'}, {'roll_center_height_front_m'; 'LLTD_front'}, [0.03; 0.55], [1.5; 3.2], [0.5; 1], [0.5; 1.2], [0.5; 1], [2.0; 3.2], {sweep; sweep}, ...
    'VariableNames', {'Quantity', 'LTSField', 'Optimum', 'PointsAtStake', 'Skidpad', 'Autocross', 'Endurance', 'PointsAtStakeFixedLLTD', 'Sweep'});
fig = hiddenFigure(testCase); ax = axes(fig);
H = vizRanking(ax, ranking);
verifyEqual(testCase, H.table.Quantity{end}, 'B');                 % biggest on top (last row = highest y)
verifyEqual(testCase, numel(H.bars), 3);
car = carDerive(carDefault());
fig2 = hiddenFigure(testCase);
H2 = vizKinematicsDashboard(fig2, car.derived, struct('tiles', {{'trail', 'toe'}}));
verifyEqual(testCase, numel(H2.ax), 2);
verifyTrue(testCase, contains(H2.ax(1).Title.String, 'trail'));
end

function testRankingStudyTinyBudget(testCase)
% no descent, two sweep points, coarse speed grid, no LLTD re-tune: the
% table has the right shape, the points at stake are non-negative, the
% file is written and rankedTargets reads it
car = carDefault();
f = [tempname '.mat']; testCase.addTeardown(@() delete(f));
R = rankingStudy(car, struct('quick', true, 'nSweep', 2, 'passes', 0, 'outFile', f, 'V_grid', 0:2:45));
verifyEqual(testCase, height(R), 6);
verifyTrue(testCase, all(R.PointsAtStake >= -1e-9));
verifyTrue(testCase, issorted(R.PointsAtStake, 'descend'));
verifyTrue(testCase, isfile(f));
[T, src] = rankedTargets(car, f);
verifyEqual(testCase, src, f);
verifyTrue(testCase, ismember(T.front.corner(1).metric, {'rollCamber', 'rcHeight'}));
verifyEqual(testCase, numel(R.Sweep{1}.Value), 2);
end
