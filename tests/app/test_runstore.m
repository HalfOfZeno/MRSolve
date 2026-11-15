function tests = test_runstore
%TEST_RUNSTORE Dashboard milestone M0 (15 Nov 2026): app/RunStore.m reads MRSolve run records, read-only, and the
% score-stage view (solveline/views/viewScore.m via stageViews) reshapes an fsScoreCar result without solving.
% Quick: toy runs (tests/solveline/toy) in a fresh temporary run root; nothing is written to the repository.
%   runTestsInBackground({'test_runstore'}, 'm0_runstore')
tests = functiontests(localfunctions);
end

function setup(tc)
repo = fileparts(fileparts(fileparts(mfilename('fullpath'))));
work = tempname; mkdir(work);
toy = fullfile(work, 'toy'); mkdir(toy);
copyfile(fullfile(repo, 'tests', 'solveline', 'toy', '*.m'), toy);
addpath(toy);
tc.TestData.work = work; tc.TestData.toy = toy;
tc.TestData.root = fullfile(work, 'root'); mkdir(tc.TestData.root);
c = fullfile(work, 'counter.txt');
tc.TestData.opts = struct('root', tc.TestData.root, 'registry', 'toyslRegistry', 'quiet', true, 'stageOpts', ...
    struct('A', struct('counterFile', c), 'B', struct('counterFile', c), 'C', struct('counterFile', c)));
end

function teardown(tc)
rmpath(tc.TestData.toy);
clear toyslA toyslB toyslC toyslV toyslM toyslDep toyslCount toyslRegistry
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testEmptyRoot(tc)
S = RunStore(tc.TestData.root);
T = S.list();
tc.verifyEqual(height(T), 0);
tc.verifyTrue(all(ismember({'runId', 'status', 'specId', 'pointsUncapped'}, T.Properties.VariableNames)));
Q = S.jobs();
tc.verifyEmpty(Q.queue); tc.verifyEmpty(Q.workers);
tc.verifyError(@() S.run('nope'), 'RunStore:noRun');
end

function testListRunAndOutputs(tc)
r1 = runSolveline(struct('id', 'TOY001A', 'x', 3), 'toy', tc.TestData.opts);
pause(1.1);                                   % run ids carry the second: keep the two ordered
r2 = runSolveline(struct('id', 'TOY001B', 'x', 4), 'toy', tc.TestData.opts);
S = RunStore(tc.TestData.root);
T = S.list();
tc.verifyEqual(height(T), 2, 'one row per run; the _cache folder is not a run');
tc.verifyEqual(T.runId{1}, r2.runId, 'newest first');
tc.verifyEqual(T.specId{2}, 'TOY001A');
tc.verifyEqual(T.status{1}, 'done');
tc.verifyEqual(T.nDone(1), 3); tc.verifyEqual(T.nStages(1), 3);
tc.verifyTrue(T.gatePass(1));
tc.verifyTrue(isnan(T.pointsUncapped(1)), 'no score stage in a toy run');
R = S.run(r1.runId);
tc.verifyEqual(R.schema, RunStore.RUN_SCHEMA);
[out, st] = S.output(r1.runId, 'B');
tc.verifyEqual(st, 'ok'); tc.verifyNotEmpty(out);
[~, st] = S.output(r1.runId, 'nope');
tc.verifyEqual(st, 'unknown-stage');
[V, st] = S.view(r1.runId, 'B');
tc.verifyEmpty(V); tc.verifyEqual(st, 'no-view', 'toy stages have no view function');
end

function testViewFileIsPreferredAndMemoInvalidates(tc)
r = runSolveline(struct('id', 'TOY002A', 'x', 5), 'toy', tc.TestData.opts);
S = RunStore(tc.TestData.root);
R = S.run(r.runId);
k = find(strcmp({R.stages.name}, 'C'));
[d, n] = fileparts(fullfile(tc.TestData.root, R.stages(k).outputsPath));
vf = fullfile(d, [n '.view.mat']);
V = struct('schema', 99, 'value', 1); save(vf, 'V');
[V1, st] = S.view(r.runId, 'C');
tc.verifyEqual(st, 'ok'); tc.verifyEqual(V1.value, 1);
pause(1.1); V = struct('schema', 99, 'value', 22); save(vf, 'V');   % a changed file is re-read
V2 = S.view(r.runId, 'C');
tc.verifyEqual(V2.value, 22);
s0 = S.stamp(r.runId); tc.verifyNotEmpty(s0);
end

function testFailedStageStatus(tc)
o = tc.TestData.opts; o.stageOpts.A.fail = true;
try, runSolveline(struct('id', 'TOY003A', 'x', 1), 'toy', o); catch, end
S = RunStore(tc.TestData.root);
T = S.list();
tc.verifyEqual(T.status{1}, 'failed');
[out, st] = S.output(T.runId{1}, 'A');
tc.verifyEmpty(out); tc.verifyEqual(st, 'failed', 'the stage''s own status when it did not finish');
[~, st] = S.output(T.runId{1}, 'B');
tc.verifyNotEqual(st, 'ok');
end

function testGateFailIsFlagged(tc)
o = tc.TestData.opts; o.stageOpts.B.zmax = 0;
runSolveline(struct('id', 'TOY005A', 'x', 3), 'toy', o);
T = RunStore(tc.TestData.root).list();
tc.verifyEqual(T.status{1}, 'gateFailed');
tc.verifyFalse(T.gatePass(1));
end

function testBrokenRecordIsListedNotFatal(tc)
runSolveline(struct('id', 'TOY004A', 'x', 2), 'toy', tc.TestData.opts);
bad = fullfile(tc.TestData.root, 'runs', '20000101T000000_badbad'); mkdir(bad);
fid = fopen(fullfile(bad, 'run.json'), 'w'); fprintf(fid, '{ not json'); fclose(fid);
T = RunStore(tc.TestData.root).list();
tc.verifyEqual(height(T), 2);
tc.verifyTrue(any(startsWith(T.status, 'unreadable')));
end

function testViewScoreReshapesWithoutSolving(tc)
out = appShellFixture();
V = viewScore(out);
tc.verifyEqual(V.schema, 2);
tc.verifyEqual({V.events.name}, {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'});
tc.verifyEqual([V.events.pointsCapped], [70 75 90 300]);
tc.verifyEqual(V.totals.capped, 535);
tc.verifyEqual(numel(V.courses.autocross), 2);
tc.verifyEqual([V.courses.autocross.t_s], [50 60], 'element k takes course k of the scorer''s vectors');
tc.verifyEqual(V.courseSpread.autocross.mean, 0.5 * 95 + 0.5 * 85, 'AbsTol', 1e-12);
tc.verifyEqual(V.courseSpread.autocross.sd, 5, 'AbsTol', 1e-12);
tc.verifyEqual(V.courseSpread.autocross.maxSlug, 'gen1');
tc.verifyEqual(V.setup.bars, [700 500]);
fn = stageViews('score'); tc.verifyEqual(func2str(fn), 'viewScore');
tc.verifyEmpty(stageViews('corners'));
end
