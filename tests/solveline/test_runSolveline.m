function tests = test_runSolveline
%TEST_RUNSOLVELINE MRSolve Step 4: solveline driver, run records, stage cache, job queue and worker (toy stages).
% Quick (~20-60 s, mostly git calls and file I/O; no physics). Every test works in a fresh temporary run root with a
% fresh copy of the toy stages (tests/solveline/toy), so nothing is written to the repository.
%   runTestsInBackground({'test_runSolveline'}, 'step4_solveline')      (or run_all_tests('solveline') in-session)
% The real 'score' stage on MR002F (~8 min) is the separate long test test_stageScore_MR002F.
tests = functiontests(localfunctions);
end

function setup(tc)
here = fileparts(mfilename('fullpath'));
tc.TestData.repo = fileparts(fileparts(here));
work = tempname; mkdir(work);
toy = fullfile(work, 'toy'); mkdir(toy);
copyfile(fullfile(here, 'toy', '*.m'), toy);
addpath(toy);                                     % the temp copies shadow tests/solveline/toy
clearToys();
tc.TestData.work = work;
tc.TestData.toy = toy;
tc.TestData.root = fullfile(work, 'root'); mkdir(tc.TestData.root);
tc.TestData.cnt = fullfile(work, 'counter.txt');
tc.TestData.spec = struct('id', 'TOY001A', 'x', 3);
end

function teardown(tc)
rmpath(tc.TestData.toy);
clearToys();
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

% ---------------------------------------------------------------------------------------------------- registry
function testRegistryOrder(tc)
tc.verifyEqual(solvelineStages(), {'derive', 'evaluate', 'export', 'visualize'});
d = solvelineStages('derive');
tc.verifyEqual({d.name}, {'spec', 'car', 'context', 'layoutMass', 'corners', 'revisions', 'setup', 'package', ...
    'loadsSizing', 'score', 'pick'});
tc.verifyEqual({d.planNo}, {'0', '1', '2', '3', '4', '5', '6', '7', '7b', '8', '9'});
e = solvelineStages('evaluate');
tc.verifyEqual({e.name}, {'spec', 'car', 'context', 'rules', 'clearance', 'structure', 'monteCarlo', 'sensitivities'});
x = solvelineStages('export'); v = solvelineStages('visualize');
tc.verifyEqual({x.name}, {'spec', 'car', 'export'});
tc.verifyEqual({v.name}, {'visualize'});
% implemented so far: score (Step 4), monteCarlo + sensitivities (Step 5), layoutMass (Step 6), corners (Step 7, 16 Nov 2026);
% every other row is a stub
all4 = [d, e, x, v];
tc.verifyEqual(unique({all4(~cellfun(@isempty, {all4.fn})).name}), {'corners', 'layoutMass', 'monteCarlo', 'score', 'sensitivities'});
tc.verifyError(@() solvelineStages('flow'), 'MRSolve:solveline');
end

% ---------------------------------------------------------------------------------------------------- record
function testRunRecordSchema(tc)
[run, out] = runSolveline(tc.TestData.spec, 'toy', base(tc));
rec = runRecordRead(run.runId, tc.TestData.root);
runRecordValidate(rec);
tc.verifyMatches(rec.runId, '^\d{8}T\d{6}_[0-9a-f]{6}$');
tc.verifyEqual(rec.status, 'done');
tc.verifyEqual(rec.solveline, 'toy');
tc.verifyEqual(rec.spec.kind, 'struct');
tc.verifyEqual(rec.spec.id, 'TOY001A');
tc.verifyMatches(rec.spec.hash, '^[0-9a-f]{16}$');
tc.verifyEqual(rec.ctx.name, 'toyctx', 'a stage summary .ctx sets the run''s ctx');
tc.verifyTrue(~isempty(regexp(rec.codeVersion.gitRev, '^[0-9a-f]{40}$', 'once')) || ~isempty(rec.codeVersion.gitError), ...
    'git revision or the reason it is missing');
if isempty(rec.codeVersion.gitError), tc.verifyTrue(islogical(rec.codeVersion.dirty)); end
for f = {'host', 'computer', 'matlab', 'release', 'numCores', 'pid', 'pool'}
    tc.verifyTrue(isfield(rec.machine, f{1}), ['machine.' f{1}]);
end
tc.verifyEqual({rec.stages.status}, {'done', 'done', 'done'});
tc.verifyEqual({rec.stages.name}, {'A', 'B', 'C'});
for k = 1:3
    s = rec.stages(k);
    tc.verifyGreaterThanOrEqual(s.wall_s, 0);
    tc.verifyMatches(s.inputsHash, '^[0-9a-f]{16}$');
    tc.verifyMatches(s.codeHash, '^[0-9a-f]{16}$');
    tc.verifyMatches(s.cacheKey, '^[0-9a-f]{16}$');
    tc.verifyTrue(isfile(fullfile(tc.TestData.root, s.outputsPath)), s.outputsPath);
    tc.verifyTrue(s.gate.pass);
    tc.verifyNotEmpty(s.started); tc.verifyNotEmpty(s.finished);
end
tc.verifyEqual(rec.stages(1).progress.fraction, 0.5, 'rc.progress is recorded');
tc.verifyEqual(rec.stages(2).gate.metrics.z, 8);
tc.verifyEqual(out.C.w, 9);
tc.verifyEqual(run.status, rec.status, 'returned record = written record');
% opts are recorded without worker handles, and a context-like struct as name + hash only
o2 = base(tc);
o2.stageOpts.A.payload = struct('name', 'big', 'hash', 'feedfeedfeedfeed', 'tracks', {{1}});
r2 = runSolveline(tc.TestData.spec, 'toy', o2);
tc.verifyEqual(r2.opts.stageOpts.A.payload.hash, 'feedfeedfeedfeed');
tc.verifyFalse(isfield(r2.opts.stageOpts.A.payload, 'tracks'));
tc.verifyFalse(isfield(r2.opts, 'beatFn'));
end

% ---------------------------------------------------------------------------------------------------- cache
function testCacheHitAndMiss(tc)
o = base(tc);
r1 = runSolveline(tc.TestData.spec, 'toy', o);
r2 = runSolveline(tc.TestData.spec, 'toy', o);
tc.verifyEqual({r2.stages.status}, {'cached', 'cached', 'cached'});
tc.verifyEqual([r2.stages.cacheHit], [true true true]);
tc.verifyEqual(r2.stages(1).cachedFrom, r1.runId);
tc.verifyEqual(countOf(tc, 'A'), 1, 'a hit does not run the stage');
tc.verifyEqual({r2.stages.cacheKey}, {r1.stages.cacheKey});
% an input change misses that stage and every stage downstream of it
o3 = o; o3.stageOpts.A.k = 5;
[r3, out3] = runSolveline(tc.TestData.spec, 'toy', o3);
tc.verifyEqual({r3.stages.status}, {'done', 'done', 'done'});
tc.verifyEqual(out3.C.w, 17);
% a different spec misses
r4 = runSolveline(struct('id', 'TOY001B', 'x', 4), 'toy', o);
tc.verifyEqual({r4.stages.status}, {'done', 'done', 'done'});
% refresh recomputes and rewrites the same keys
r5 = runSolveline(tc.TestData.spec, 'toy', setfield(o, 'cache', 'refresh')); %#ok<SFLD>
tc.verifyEqual({r5.stages.status}, {'done', 'done', 'done'});
tc.verifyEqual({r5.stages.cacheKey}, {r1.stages.cacheKey});
tc.verifyEqual(countOf(tc, 'A'), 4);
end

function testCacheInvalidatesOnCodeChange(tc)
o = base(tc);
r1 = runSolveline(tc.TestData.spec, 'toy', o);
appendComment(tc, 'toyslDep');                           % declared dependency of A
r2 = runSolveline(tc.TestData.spec, 'toy', o);
tc.verifyEqual({r2.stages.status}, {'done', 'done', 'done'}, 'dependency edit re-runs A and everything after it');
tc.verifyNotEqual(r2.stages(1).codeHash, r1.stages(1).codeHash);
tc.verifyEqual(r2.stages(1).inputsHash, r1.stages(1).inputsHash, 'same inputs, new code');
appendComment(tc, 'toyslB');                             % the stage file itself
r3 = runSolveline(tc.TestData.spec, 'toy', o);
tc.verifyEqual({r3.stages.status}, {'cached', 'done', 'done'});
appendComment(tc, 'toyslCount');                         % not declared: the contract is "declared deps only"
r4 = runSolveline(tc.TestData.spec, 'toy', o);
tc.verifyEqual({r4.stages.status}, {'cached', 'cached', 'cached'});
% the key is a pure function of (name, code hash, inputs hash): no date, run id or version enters
k1 = stageCache('key', 'A', r4.stages(1).codeHash, r4.stages(1).inputsHash);
tc.verifyEqual(k1, r4.stages(1).cacheKey);
tc.verifyEqual(stageCache('key', 'A', r4.stages(1).codeHash, r4.stages(1).inputsHash), k1);
tc.verifyNotEqual(stageCache('key', 'B', r4.stages(1).codeHash, r4.stages(1).inputsHash), k1);
end

function testStageVersionFieldRejected(tc)
o = struct('root', tc.TestData.root, 'registry', 'toyslRegistry', 'quiet', true);
tc.verifyError(@() runSolveline(tc.TestData.spec, 'toyv', o), 'MRSolve:stageDef');
end

function testMissingDependencyIsAnError(tc)
o = struct('root', tc.TestData.root, 'registry', 'toyslRegistry', 'quiet', true);
tc.verifyError(@() runSolveline(tc.TestData.spec, 'toym', o), 'MRSolve:cache:dep');
tc.verifyError(@() stageCache('codeHash', 'toyslA', {'no/such/folder'}, tc.TestData.work), 'MRSolve:cache:dep');
end

function testCorruptCacheEntryIsAMiss(tc)
o = base(tc);
r1 = runSolveline(tc.TestData.spec, 'toy', o);
f = fullfile(tc.TestData.root, r1.stages(1).outputsPath);
fid = fopen(f, 'w'); fprintf(fid, 'not a mat file'); fclose(fid);
r2 = tc.verifyWarning(@() runSolveline(tc.TestData.spec, 'toy', o), 'MRSolve:cache:corrupt');
tc.verifyEqual(r2.stages(1).status, 'done');
tc.verifyTrue(isfile(strrep(f, '.mat', '.corrupt.mat')));
end

% ---------------------------------------------------------------------------------------------------- outcomes
function testStubStageErrorsClearly(tc)
id = slNewId();
o = struct('root', tc.TestData.root, 'quiet', true, 'stages', {{'revisions'}}, 'runId', id);
tc.verifyError(@() runSolveline(tc.TestData.spec, 'derive', o), 'MRSolve:notImplemented');
rec = runRecordRead(id, tc.TestData.root);
k = find(strcmp({rec.stages.name}, 'revisions'));
tc.verifyEqual(rec.status, 'failed');
tc.verifyEqual(rec.stages(k).status, 'failed');
tc.verifyMatches(rec.stages(k).error.message, 'not implemented \(Step \d+\)');
tc.verifyTrue(all(strcmp({rec.stages([1:k - 1, k + 1:end]).status}, 'skipped')));
% every stub says so, in the decided order
for w = solvelineStages()
    rows = solvelineStages(w{1});
    for r = rows(cellfun(@isempty, {rows.fn}))
        try
            stageNotImplemented(r, w{1}); tc.verifyFail('no error');
        catch ME
            tc.verifyEqual(ME.identifier, 'MRSolve:notImplemented');
            tc.verifyMatches(ME.message, sprintf('''%s''.*not implemented \\(Step %d\\)', r.name, r.step));
        end
    end
end
end

function testStageErrorRecordedAndRethrown(tc)
o = base(tc); o.stageOpts.A.fail = true; o.runId = slNewId();
tc.verifyError(@() runSolveline(tc.TestData.spec, 'toy', o), 'toy:fail');
rec = runRecordRead(o.runId, tc.TestData.root);
tc.verifyEqual(rec.status, 'failed');
tc.verifyEqual(rec.error.identifier, 'toy:fail');
tc.verifyEqual(rec.error.stage, 'A');
tc.verifyEqual({rec.stages.status}, {'failed', 'notRun', 'notRun'});
tc.verifyEqual(rec.stages(1).error.identifier, 'toy:fail');
end

function testGateFailStops(tc)
o = base(tc); o.stageOpts.B.zmax = 1;
r = runSolveline(tc.TestData.spec, 'toy', o);
tc.verifyEqual(r.status, 'gateFailed');
tc.verifyEqual({r.stages.status}, {'done', 'gateFailed', 'notRun'});
tc.verifyFalse(r.stages(2).gate.pass);
o.stopOnGateFail = false;
r = runSolveline(tc.TestData.spec, 'toy', o);
tc.verifyEqual(r.status, 'gateFailed');
tc.verifyEqual({r.stages.status}, {'cached', 'gateFailed', 'done'});
end

function testCancelBetweenStages(tc)
o = base(tc); o.stageOpts.A.cancelDuring = true; o.cancelFile = fullfile(tc.TestData.work, 'run.cancel');
r = runSolveline(tc.TestData.spec, 'toy', o);
tc.verifyEqual(r.status, 'cancelled');
tc.verifyEqual({r.stages.status}, {'done', 'cancelled', 'cancelled'});
tc.verifyEqual(countOf(tc, 'B'), 0);
end

function testResumeKeepsAttempts(tc)
o = base(tc); o.runId = slNewId();
r1 = runSolveline(tc.TestData.spec, 'toy', o);
r1.status = 'running'; r1.stages(2).status = 'running';              % as left by a crash during stage B
runRecordWrite(fullfile(tc.TestData.root, 'runs', o.runId), r1);
r2 = runSolveline(tc.TestData.spec, 'toy', o);
tc.verifyEqual(r2.runId, o.runId);
tc.verifyEqual(r2.attempt, 2);
tc.verifyNumElements(r2.attempts, 1);
tc.verifyEqual(r2.attempts{1}.lastStage, 'B');
tc.verifyEqual(r2.created, r1.created);
tc.verifyEqual({r2.stages.status}, {'cached', 'cached', 'cached'}, 'finished stages come back from their checkpoints');
tc.verifyError(@() runSolveline(struct('id', 'TOY009A', 'x', 1), 'toy', o), 'MRSolve:resume:mismatch');
end

function testOptionErrors(tc)
s = tc.TestData.spec; o = base(tc);
tc.verifyError(@() runSolveline(s, 'toy', setfield(o, 'bogus', 1)), 'MRSolve:opts'); %#ok<SFLD>
tc.verifyError(@() runSolveline(s, 'toy', setfield(o, 'stages', {'Z'})), 'MRSolve:stages'); %#ok<SFLD>
o2 = o; o2.stageOpts.Z = struct();
tc.verifyError(@() runSolveline(s, 'toy', o2), 'MRSolve:stageOpts');
o3 = o; o3.stageOpts.A.nope = 1;
tc.verifyError(@() runSolveline(s, 'toy', o3), 'MRSolve:stageOpts');
tc.verifyError(@() runSolveline('MR999Z', 'derive', struct('root', tc.TestData.root, 'quiet', true)), 'MRSolve:spec:notFound');
tc.verifyError(@() runSolveline(struct('x', 1), 'toy', o), 'MRSolve:spec');
% the score stage refuses a spec struct before any compute
tc.verifyError(@() runSolveline(s, 'derive', struct('root', tc.TestData.root, 'quiet', true, 'stages', {{'score'}})), ...
    'MRSolve:score:spec');
end

% ---------------------------------------------------------------------------------------------------- jobs
function testSubmitStatusRoundTrip(tc)
R = struct('root', tc.TestData.root);
o = base(tc); o = rmfield(o, 'quiet');
t = tic; id = submitJob(tc.TestData.spec, 'toy', o); dt = toc(t);
tc.verifyLessThan(dt, 1, 'submitJob returns in under 1 s');
tc.verifyMatches(id, '^\d{8}T\d{6}_[0-9a-f]{6}$');
tc.verifyTrue(isfile(fullfile(tc.TestData.root, 'jobs', 'queue', [id '.job.json'])));
job = slJsonRead(fullfile(tc.TestData.root, 'jobs', 'queue', [id '.job.json']));
tc.verifyEqual(job.schema, 'MRSolve.job/1');
tc.verifyEqual(job.runId, id);
tc.verifyEqual(job.solveline, 'toy');
tc.verifyFalse(isfield(job.opts, 'root'), 'root is not forwarded');
t = tic; st = jobStatus(id, R); dt = toc(t);
tc.verifyLessThan(dt, 1, 'jobStatus returns in under 1 s');
tc.verifyEqual(st.state, 'queued');
tc.verifyEqual(st.spec, 'TOY001A');
tc.verifyEqual(st.runStatus, '');
tc.verifyFalse(st.cancelRequested);
cancelJob(id, R);
st = jobStatus(id, R);
tc.verifyTrue(st.cancelRequested);
lst = jobStatus('', R);
tc.verifyNumElements(lst, 1);
tc.verifyEqual(lst(1).jobId, id);
tc.verifyError(@() jobStatus('20260101T000000_abcdef', R), 'MRSolve:job:unknown');
end

function testSubmitRejectsWhatCannotBeAJob(tc)
s = tc.TestData.spec; R = tc.TestData.root;
tc.verifyError(@() submitJob(s, 'toy', struct('root', R, 'registry', 'toyslRegistry', 'pool', [])), 'MRSolve:opts');
tc.verifyError(@() submitJob(s, 'toy', struct('root', R, 'registry', 'toyslRegistry', 'runId', slNewId())), 'MRSolve:opts');
tc.verifyError(@() submitJob(s, 'toy', struct('root', R, 'registry', 'toyslRegistry', ...
    'stageOpts', struct('A', struct('k', @sin)))), 'MRSolve:opts');
tc.verifyError(@() submitJob(s, 'nope', struct('root', R, 'registry', 'toyslRegistry')), 'MRSolve:solveline');
tc.verifyError(@() submitJob(s, 'toy', struct('root', R, 'registry', 'toyslRegistry', 'stages', {{'Q'}})), 'MRSolve:stages');
tc.verifyEmpty(dir(fullfile(R, 'jobs', 'queue', '*.job.json')), 'nothing queued by a rejected submit');
end

% ---------------------------------------------------------------------------------------------------- worker
function testWorkerRunsOneJob(tc)
R = struct('root', tc.TestData.root);
id = submitJob(tc.TestData.spec, 'toy', base(tc));
w = mrsolveWorker(workerOpts(tc, 1));
tc.verifyEqual(w.stoppedBy, 'maxJobs');
tc.verifyNumElements(w.jobs, 1);
tc.verifyEqual(w.jobs(1).jobId, id);
tc.verifyEqual(w.jobs(1).final, 'done');
st = jobStatus(id, R);
tc.verifyEqual(st.state, 'done');
tc.verifyEqual(st.runStatus, 'done');
tc.verifyEqual(st.attempts, 1);
tc.verifyEqual({st.stages.status}, {'done', 'done', 'done'});
tc.verifyTrue(isfile(fullfile(tc.TestData.root, 'jobs', 'done', [id '.job.json'])));
rec = runRecordRead(id, tc.TestData.root);
tc.verifyEqual(rec.job.jobId, id);
tc.verifyEqual(rec.job.workerId, w.workerId);
hb = slJsonRead(fullfile(tc.TestData.root, 'jobs', 'workers', [w.workerId '.heartbeat.json']));
tc.verifyEqual(hb.state, 'stopped');
tc.verifyEqual(hb.heartbeatMode, 'loop');
end

function testWorkerCancelsQueuedJob(tc)
R = struct('root', tc.TestData.root);
id = submitJob(tc.TestData.spec, 'toy', base(tc));
cancelJob(id, R);
w = mrsolveWorker(workerOpts(tc, 1));
tc.verifyEqual(w.stoppedBy, 'idle');
st = jobStatus(id, R);
tc.verifyEqual(st.state, 'cancelled');
tc.verifyEqual(countOf(tc, 'A'), 0, 'a job cancelled in the queue never runs');
tc.verifyEmpty(dir(fullfile(tc.TestData.root, 'jobs', '*.cancel')));
end

function testWorkerRequeuesStaleJob(tc)
R = struct('root', tc.TestData.root);
id = submitJob(tc.TestData.spec, 'toy', base(tc));
q = fullfile(tc.TestData.root, 'jobs', 'queue', [id '.job.json']);
r = fullfile(tc.TestData.root, 'jobs', 'running', [id '.job.json']);
job = slJsonRead(q);
job.workerId = 'ghost-worker'; job.attempts = 1;
[~, u] = slNow(); job.claimedUnix = u - 3600;          % claimed an hour ago by a worker with no heartbeat at all
slJsonWrite(r, job); delete(q);
w = mrsolveWorker(workerOpts(tc, 1));
tc.verifyEqual(w.jobs(1).final, 'done');
st = jobStatus(id, R);
tc.verifyEqual(st.state, 'done');
tc.verifyEqual(st.attempts, 2);
done = slJsonRead(fullfile(tc.TestData.root, 'jobs', 'done', [id '.job.json']));
tc.verifyEqual({done.history.event}, {'submitted', 'requeued', 'claimed', 'finished'});
% a job that went stale maxAttempts times is failed, not re-queued forever
id2 = submitJob(tc.TestData.spec, 'toy', base(tc));
q2 = fullfile(tc.TestData.root, 'jobs', 'queue', [id2 '.job.json']);
job2 = slJsonRead(q2); job2.workerId = 'ghost-worker'; job2.attempts = 3; job2.claimedUnix = u - 3600;
slJsonWrite(fullfile(tc.TestData.root, 'jobs', 'running', [id2 '.job.json']), job2); delete(q2);
mrsolveWorker(workerOpts(tc, 1));
st2 = jobStatus(id2, R);
tc.verifyEqual(st2.state, 'failed');
tc.verifyMatches(st2.error, 'MRSolve:worker:stale');
end

function testWorkerKeepsLiveWorkersJob(tc)
% a job whose worker heartbeat is fresh is NOT taken over
R = struct('root', tc.TestData.root);
id = submitJob(tc.TestData.spec, 'toy', base(tc));
q = fullfile(tc.TestData.root, 'jobs', 'queue', [id '.job.json']);
job = slJsonRead(q); job.workerId = 'busy-worker'; job.attempts = 1; [iso, u] = slNow(); job.claimedUnix = u - 3600;
slJsonWrite(fullfile(tc.TestData.root, 'jobs', 'running', [id '.job.json']), job); delete(q);
slJsonWrite(fullfile(tc.TestData.root, 'jobs', 'workers', 'busy-worker.heartbeat.json'), struct('workerId', 'busy-worker', ...
    'beat', iso, 'beatUnix', u, 'state', 'busy', 'stage', 'A', 'staleAfter_s', 180));
w = mrsolveWorker(workerOpts(tc, 1));
tc.verifyEqual(w.stoppedBy, 'idle');
st = jobStatus(id, R);
tc.verifyEqual(st.state, 'running');
tc.verifyTrue(st.worker.alive);
end

function testWorkerSurvivesFailingJob(tc)
R = struct('root', tc.TestData.root);
ob = base(tc); ob.stageOpts.A.fail = true;
idBad = submitJob(tc.TestData.spec, 'toy', ob);
idGood = submitJob(struct('id', 'TOY001B', 'x', 4), 'toy', base(tc));
w = mrsolveWorker(workerOpts(tc, 2));
tc.verifyEqual({w.jobs.final}, {'failed', 'done'});
sb = jobStatus(idBad, R);
tc.verifyEqual(sb.state, 'failed');
tc.verifyMatches(sb.error, 'failed on purpose');
tc.verifyEqual(jobStatus(idGood, R).state, 'done');
end

function testWorkerOptionErrors(tc)
tc.verifyError(@() mrsolveWorker(struct('bogus', 1)), 'MRSolve:worker:opts');
tc.verifyError(@() mrsolveWorker(struct('pool', 'threads', 'jobRunner', 'pool')), 'MRSolve:worker:opts');
tc.verifyError(@() mrsolveWorker(struct('pool', 'gpu')), 'MRSolve:worker:opts');
end

% ---------------------------------------------------------------------------------------------------- static
function testNoGetenvInLibrary(tc)
d = dir(fullfile(tc.TestData.repo, 'solveline', '**', '*.m'));
tc.assertNotEmpty(d);
for k = 1:numel(d)
    code = regexprep(fileread(fullfile(d(k).folder, d(k).name)), '%[^\n]*', '');
    tc.verifyEmpty(regexp(code, '\<(getenv|setenv|evalin|assignin|global)\>', 'match'), d(k).name);
end
end

% ---------------------------------------------------------------------------------------------------- helpers
function o = base(tc)
c = tc.TestData.cnt;
o = struct('root', tc.TestData.root, 'registry', 'toyslRegistry', 'quiet', true, 'stageOpts', ...
    struct('A', struct('counterFile', c), 'B', struct('counterFile', c), 'C', struct('counterFile', c)));
end

function o = workerOpts(tc, maxJobs)
o = struct('root', tc.TestData.root, 'pool', 'none', 'maxJobs', maxJobs, 'exitWhenIdle', true, 'pollSeconds', 0.05, ...
    'heartbeatThread', false, 'quiet', true, 'diary', false);
end

function n = countOf(tc, name)
f = tc.TestData.cnt;
if ~isfile(f), n = 0; return, end
n = nnz(strcmp(strsplit(strtrim(fileread(f)), newline), name));
end

function appendComment(tc, fn)
f = fullfile(tc.TestData.toy, [fn '.m']);
fid = fopen(f, 'a'); fprintf(fid, '%% edited by the test %s\n', slRandHex(6)); fclose(fid);
clear(fn);
end

function clearToys()
clear toyslA toyslB toyslC toyslV toyslM toyslDep toyslCount toyslRegistry
end
