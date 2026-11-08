function tests = test_stageScore_MR002F
%TEST_STAGESCORE_MR002F MRSolve Step 4, LONG (~8-12 min): the derive stage 'score' end to end on MR002F, legacy fidelity.
% It lives in tests/solveline/long so that run_all_tests('solveline') stays the quick suite; run it by name:
%   runTestsInBackground({'test_stageScore_MR002F'}, 'step4_score')
%   -> tests\results\step4_score.log while running, step4_score.txt when done
%
% Needs Step 1 (fsScoreCar, buildScoringContext, contentHash) and Step 3 (buildCar('MR002F'), car/specs/MR002F.m);
% without Step 3 every test is reported Incomplete (assumption failed), not Failed.
% setupOnce runs the stage ONCE (buildCar + one legacy fsScoreCar, ~410 s) in a temporary run root, then once more
% (a cache hit, seconds). Expected log line:
%   STEP4 score MR002F legacy: 368.2661 pts (expected 368.2661, baseline 368.26xx, diff 0), ...
tests = functiontests(localfunctions);
end

function setupOnce(tc)
here = fileparts(mfilename('fullpath'));                 % tests/solveline/long
repo = fileparts(fileparts(fileparts(here)));
tc.TestData.repo = repo;
tc.assumeTrue(exist('buildCar', 'file') == 2, 'buildCar (MRSolve Step 3) is not on the path');
tc.assumeTrue(isfile(fullfile(repo, 'car', 'specs', 'MR002F.m')), 'car/specs/MR002F.m (MRSolve Step 3) is missing');
root = tempname; mkdir(root);
tc.TestData.root = root;
tc.TestData.E = load(fullfile(repo, 'tests', 'baseline', 'MR002F_score.mat'));
ctx = buildScoringContext(struct('TminSource', 'legacy-FSG26-scaled'));
tc.TestData.ctx = ctx;
o = struct('root', root, 'stages', {{'score'}}, 'stageOpts', struct('score', struct('fidelity', 'legacy', 'ctx', ctx)));
tc.TestData.opts = o;
t = tic; [run, out] = runSolveline('MR002F', 'derive', o); t1 = toc(t);
t = tic; [run2, out2] = runSolveline('MR002F', 'derive', o); t2 = toc(t);
tc.TestData.run = run; tc.TestData.out = out; tc.TestData.t1 = t1;
tc.TestData.run2 = run2; tc.TestData.out2 = out2; tc.TestData.t2 = t2;
S = out.score.S; E = tc.TestData.E;
fprintf(['STEP4 score MR002F legacy: %.4f pts (expected 368.2661, baseline %.6f, diff %.3g), per event %s, ' ...
    'bars %s, branch %s; first run %.0f s (%s), re-run %.1f s (%s); run %s, cache key %s\n'], ...
    S.pointsUncapped.total, E.points, S.pointsUncapped.total - E.points, mat2str(S.pointsUncapped.perEvent, 8), ...
    mat2str(S.bars), S.legacy.used, t1, run.stages(strcmp({run.stages.name}, 'score')).status, t2, ...
    run2.stages(strcmp({run2.stages.name}, 'score')).status, run.runId, run.stages(strcmp({run.stages.name}, 'score')).cacheKey);
end

function teardownOnce(tc)
if isfield(tc.TestData, 'root') && isfolder(tc.TestData.root), rmdir(tc.TestData.root, 's'); end
end

function testScoreReproducesBaseline(tc)
S = tc.TestData.out.score.S; E = tc.TestData.E;
tc.verifyEqual(S.pointsUncapped.total, 368.2661, 'AbsTol', 1e-4, 'MR002F legacy total (expected 368.2661)');
tc.verifyEqual(S.pointsUncapped.total, E.points, 'AbsTol', 0.01, 'vs tests/baseline/MR002F_score.mat');
tc.verifyEqual(S.pointsUncapped.perEvent, E.perEvent, 'AbsTol', 0.01);
tc.verifyEqual(S.bars, E.A, 'anti-roll bars (exact)');
tc.verifyEqual(S.fidelity, 'legacy');
end

function testRunRecord(tc)
run = tc.TestData.run;
rec = runRecordRead(run.runId, tc.TestData.root);
k = find(strcmp({rec.stages.name}, 'score'));
s = rec.stages(k);
tc.verifyEqual(rec.status, 'done');
tc.verifyEqual(rec.spec.id, 'MR002F');
tc.verifyEqual(rec.spec.file, 'car/specs/MR002F.m');
tc.verifyEqual(rec.ctx.name, tc.TestData.ctx.name);
tc.verifyEqual(rec.ctx.hash, tc.TestData.ctx.hash);
tc.verifyEqual(s.status, 'done');
tc.verifyTrue(all(strcmp({rec.stages([1:k - 1, k + 1:end]).status}, 'skipped')));
tc.verifyTrue(s.gate.pass);
tc.verifyEqual(s.summary.pointsUncapped.total, tc.TestData.out.score.S.pointsUncapped.total, 'AbsTol', 1e-9);
tc.verifyGreaterThan(s.codeFiles, 100, 'the score stage hashes the library it depends on');
tc.verifyTrue(any(contains(s.warnings, 'sigma not recorded')));
tc.verifyEqual(rec.opts.stageOpts.score.ctx.hash, tc.TestData.ctx.hash, 'the context is recorded by name + hash only');
tc.verifyGreaterThan(s.wall_s, 60, 'a real legacy score takes minutes');
end

function testSecondRunIsACacheHit(tc)
r2 = tc.TestData.run2;
s = r2.stages(strcmp({r2.stages.name}, 'score'));
tc.verifyEqual(s.status, 'cached');
tc.verifyEqual(s.cachedFrom, tc.TestData.run.runId);
tc.verifyLessThan(tc.TestData.t2, 60, 'a cache hit fits inside one interactive call');
tc.verifyEqual(tc.TestData.out2.score.S.pointsUncapped.total, tc.TestData.out.score.S.pointsUncapped.total);
end

function testWorkerJobOnRealStage(tc)
% the same score through the job queue; needs the context saved under its name (a job file holds text only)
ctxFile = fullfile(tc.TestData.repo, 'data', 'scoring', [tc.TestData.ctx.name '.mat']);
tc.assumeTrue(isfile(ctxFile), sprintf(['%s is missing: save it once with saveScoringContext(buildScoringContext(' ...
    'struct(''TminSource'', ''legacy-FSG26-scaled''))) to run this test'], ctxFile));
R = tc.TestData.root;
id = submitJob('MR002F', 'derive', struct('root', R, 'stages', {{'score'}}, 'stageOpts', ...
    struct('score', struct('fidelity', 'legacy', 'ctx', tc.TestData.ctx.name))));
w = mrsolveWorker(struct('root', R, 'pool', 'none', 'maxJobs', 1, 'exitWhenIdle', true, 'pollSeconds', 0.1, ...
    'heartbeatThread', false, 'quiet', true, 'diary', false));
tc.verifyEqual(w.jobs(1).final, 'done');
st = jobStatus(id, struct('root', R));
tc.verifyEqual(st.state, 'done');
rec = runRecordRead(id, R);
s = rec.stages(strcmp({rec.stages.name}, 'score'));
tc.verifyEqual(s.status, 'cached', 'the saved context has the same hash, so the job reuses the first run''s score');
tc.verifyEqual(s.summary.pointsUncapped.total, tc.TestData.out.score.S.pointsUncapped.total, 'AbsTol', 1e-9);
end

function testDeclaredDepsCoverCallTree(tc)
% every code file the score stage can reach statically must be inside its declared dependencies
def = stageScore();
[~, manifest] = stageCache('codeHash', 'stageScore', def.deps, tc.TestData.repo);
covered = lower({manifest.path});
req = matlab.codetools.requiredFilesAndProducts(which('stageScore'));
repoSlash = lower([strrep(tc.TestData.repo, '\', '/') '/']);
missing = {};
for k = 1:numel(req)
    f = lower(strrep(req{k}, '\', '/'));
    if ~startsWith(f, repoSlash), continue, end            % toolbox files are versioned by the MATLAB release
    rel = f(numel(repoSlash) + 1:end);
    if startsWith(rel, 'solveline/'), continue, end         % the runner itself, not stage physics
    if ~any(strcmp(rel, covered)), missing{end + 1} = rel; end %#ok<AGROW>
end
tc.verifyEmpty(missing, sprintf('stageScore deps miss: %s - add them to stageScore>definition', strjoin(missing, ', ')));
end
