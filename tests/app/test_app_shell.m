function tests = test_app_shell
%TEST_APP_SHELL Dashboard M0/M1 (15 Nov 2026): the MRSolve app opens hidden on a temporary run root, visits every page,
% shows the Lap & events points of a run whose 'score' stage wrote a view, and never solves: a tripwire folder in front
% of the path shadows the solver / scorer names with functions that error.
% Needs figure windows (uifigure): run in a desktop session; under matlab -batch it is filtered (assumption).
tests = functiontests(localfunctions);
end

function setup(tc)
tc.assumeTrue(feature('ShowFigureWindows') ~= 0, 'needs figure windows (uifigure)');
work = tempname; mkdir(work); tc.TestData.work = work;
fx = fullfile(work, 'fx'); mkdir(fx); tc.TestData.fx = fx;
% a one-stage solveline whose stage is named 'score' and returns a fixed fsScoreCar-shaped output (appShellFixture):
% runSolveline then writes the real view (stageViews('score') = viewScore) beside the cached output
writeFile(fullfile(fx, 'shellRegistry.m'), { ...
    'function R = shellRegistry(which)', ...
    'if nargin < 1, R = {''shell''}; return, end', ...
    'R = cell2struct({''score'', ''Score (fixture)'', ''8'', ''shellScoreStage'', 4}, {''name'', ''label'', ''planNo'', ''fn'', ''step''}, 2)'';', ...
    'end'});
writeFile(fullfile(fx, 'shellScoreStage.m'), { ...
    'function out = shellScoreStage(spec, in, rc) %#ok<INUSD>', ...
    'if nargin == 0, out = struct(''name'', ''score'', ''deps'', {{}}, ''summary'', @summ); return, end', ...
    'out = appShellFixture();', ...
    'end', ...
    'function s = summ(o)', ...
    's = struct(''fidelity'', o.fidelity, ''ctx'', o.ctx, ''pointsUncapped'', struct(''total'', o.S.pointsUncapped.total), ...', ...
    '    ''pointsCapped'', struct(''total'', o.S.pointsCapped.total));', ...
    'end'});
addpath(fx);
tc.TestData.root = fullfile(work, 'root'); mkdir(tc.TestData.root);
o = struct('root', tc.TestData.root, 'registry', 'shellRegistry', 'quiet', true);
tc.TestData.runA = runSolveline(struct('id', 'SHELL01A'), 'shell', o);
pause(1.1);
tc.TestData.runB = runSolveline(struct('id', 'SHELL01B'), 'shell', o);
% tripwire: every solver / scorer name the app must never call errors when called
trip = fullfile(work, 'trip'); mkdir(trip); tc.TestData.trip = trip;
for n = {'carDerive', 'build_vehicle', 'build_ggv', 'lap_sim', 'fsScoreCar', 'fsScore2027', 'yawMomentDiagram', ...
        'transientLapSim', 'buildCar', 'buildScoringContext', 'solveCornerPose', 'bestArbMMM', 'ayCalibration'}
    writeFile(fullfile(trip, [n{1} '.m']), {sprintf('function varargout = %s(varargin)', n{1}), ...
        sprintf('error(''tripwire:%s'', ''The dashboard called %s.'');', n{1}, n{1}), 'end'});
end
end

function teardown(tc)
if isfield(tc.TestData, 'app') && isvalid(tc.TestData.app), delete(tc.TestData.app); end
if isfield(tc.TestData, 'trip'), rmpath(tc.TestData.trip); end
if isfield(tc.TestData, 'fx'), rmpath(tc.TestData.fx); end
clear shellRegistry shellScoreStage
if isfield(tc.TestData, 'work') && isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testEveryPageOpensWithoutSolving(tc)
addpath(tc.TestData.trip, '-begin');
S = RunStore(tc.TestData.root);
app = MRSolve(S, '', '', struct('visible', false)); tc.TestData.app = app;
tc.verifyEqual(app.runA, tc.TestData.runB.runId, 'newest run first');
tc.verifySubstring(app.bannerText(), 'SHELL01B');
tc.verifySubstring(app.bannerText(), 'capped');
for k = 1:numel(MRSolve.PAGES)
    app.show(MRSolve.PAGES{k});
    tc.verifyEqual(app.statusText(), '', sprintf('page %s: %s', MRSolve.PAGES{k}, app.statusText()));
end
end

function testLapPageShowsTheScoreView(tc)
addpath(tc.TestData.trip, '-begin');
S = RunStore(tc.TestData.root);
[V, st] = S.view(tc.TestData.runA.runId, 'score');
tc.verifyEqual(st, 'ok'); tc.verifyEqual(V.schema, 1);
R = S.run(tc.TestData.runA.runId);
[d, n] = fileparts(fullfile(tc.TestData.root, R.stages(1).outputsPath));
tc.verifyTrue(isfile(fullfile(d, [n '.view.mat'])), 'runSolveline wrote the view beside the output');
app = MRSolve(S, tc.TestData.runA.runId, tc.TestData.runB.runId, struct('visible', false)); tc.TestData.app = app;
app.show('Lap');
tc.verifyEqual(app.statusText(), '');
P = app.pages.Lap;
tc.verifyEqual(height(P.ui.table.Data), 5, 'four events + total');
tc.verifyEqual(P.ui.table.Data.capped(end), 535);
app.show('Runs');
tc.verifyEqual(height(app.pages.Runs.ui.runs.Data), 2);
end

function writeFile(f, lines)
fid = fopen(f, 'w'); fprintf(fid, '%s\n', lines{:}); fclose(fid);
end
