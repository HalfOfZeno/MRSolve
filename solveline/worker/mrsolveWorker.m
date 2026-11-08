function summary = mrsolveWorker(opts)
%MRSOLVEWORKER The MRSolve job-queue worker: run it in a MATLAB you keep open; it owns all long compute.
%
%   mrsolveWorker()                                    process pool, client runner, runs until stopped
%   mrsolveWorker(struct('pool', 'threads'))           thread pool instead
%   summary = mrsolveWorker(struct('maxJobs', 1, 'exitWhenIdle', true, 'pool', 'none'))   one job, in-process (tests)
%
% WHY. An interactive / MCP call dies at ~60 s. So an MCP call only drops a job file (submitJob, < 1 s) and later reads
% status (jobStatus: job file + run.json + this worker's heartbeat). This worker claims jobs, runs runSolveline and
% keeps one parallel pool alive between jobs (no pool start-up per run). A run that dies resumes from its stage
% checkpoints: finished stages are in the stage cache, keyed by input hash, so the re-run gets them back at once.
%
% LOOP (every opts.pollSeconds while idle)
%   1. heartbeat: <root>/jobs/workers/<workerId>.heartbeat.json (state, job, stage, pool, stale limit). With the
%      heartbeat thread (default) a backgroundPool thread also touches <workerId>.alive every heartbeatSeconds, so the
%      worker stays visibly alive while the client is busy inside a long stage; if the MATLAB process dies, both stop.
%   2. stop: if <workerId>.stop exists (stopWorker()), finish the job in hand, then exit.
%   3. stale jobs: a job in jobs/running whose worker has been silent longer than that worker's declared limit (or
%      whose worker says 'stopped') is moved back to jobs/queue (attempt + 1, its run.json marked 'interrupted'); after
%      opts.maxAttempts attempts it goes to jobs/failed instead.
%   4. cancels: <root>/jobs/<jobId>.cancel moves a queued job to jobs/cancelled without running it.
%   5. claim: the oldest jobs/queue/*.job.json (by its submittedUnix, so a re-queued job keeps its place) is claimed
%      by ONE atomic rename into jobs/running (two workers cannot both win), then run:
%        'client' runner (default): runSolveline in this MATLAB, opts.pool passed to the stages for their parfeval
%                 fan-out (seeds, ensemble courses, Monte Carlo); cancel takes effect at the next stage boundary or
%                 rc.checkCancel(); the command-window output goes to runs/<runId>/console.log.
%        'pool' runner: each job is one parfeval future on a PROCESS pool (up to opts.concurrentJobs at once);
%                 cancel is immediate (the future is cancelled); stages then run serially inside the job.
%   6. finish: the job file moves to jobs/done (run status done | gateFailed), jobs/failed or jobs/cancelled. A job
%      error never stops the worker: it is printed, written to run.json and to the job file.
%   Ctrl+C: the job in hand is moved back to jobs/queue (it resumes on the next start), the heartbeat says 'stopped'.
%
% OPTS (all optional; unknown fields are an ERROR)
%   .root              run root holding jobs/ and runs/ (default slRoot())
%   .pool              'processes' (default) | 'threads' | 'none'. An already open pool of that type is kept; an
%                      open pool of the OTHER type is an ERROR (delete it, or ask for that type). Process pools get
%                      IdleTimeout = Inf so they survive idle nights. Checked before every job; re-created if dead.
%   .numWorkers        pool size ([] = cluster profile default)
%   .jobRunner         'client' (default) | 'pool' (needs pool = 'processes': runSolveline uses Java)
%   .concurrentJobs    pool runner: jobs at once (default = pool size); client runner: always 1
%   .pollSeconds       2      idle polling period, s
%   .heartbeatSeconds  10     heartbeat period, s
%   .heartbeatThread   true   use the backgroundPool liveness thread (false: heartbeats only from the loop/stages)
%   .staleMinutes      3      silence after which OTHER workers re-queue this worker's job (heartbeat thread on)
%   .staleMinutesNoThread 120 the same without the thread (a long stage writes nothing for its whole duration)
%   .maxAttempts       3      a job that went stale this many times goes to jobs/failed
%   .maxJobs           Inf    exit after starting this many jobs (tests: 1)
%   .exitWhenIdle      false  exit when the queue is empty (tests)
%   .diary             true   client runner: copy the command window to runs/<runId>/console.log
%   .quiet             false
%   .workerId          ''     default '<host>_<pid>_<6 hex>'
%
% OUTPUT summary (when the loop ends normally): .workerId .stoppedBy ('stop file' | 'maxJobs' | 'idle')
%   .jobs struct array .jobId .final ('done' | 'gateFailed' | 'failed' | 'cancelled') .wall_s
if nargin < 1 || isempty(opts), opts = struct(); end
o = parseOpts(opts);
d = slJobDirs(o.root, true);
host = char(java.net.InetAddress.getLocalHost().getHostName());
pid = feature('getpid');
wid = o.workerId;
if isempty(wid)
    newId = slNewId();
    wid = sprintf('%s_%d_%s', regexprep(host, '[^A-Za-z0-9-]', '-'), pid, newId(end - 5:end));
end
hbFile = fullfile(d.workers, [wid '.heartbeat.json']);
aliveFile = fullfile(d.workers, [wid '.alive']);
stopFile = fullfile(d.workers, [wid '.stop']);
[startIso, ~] = slNow();
state = 'starting'; jobNow = ''; stageNow = ''; nStarted = 0;
hbMode = 'loop'; hbThreadError = ''; hbF = []; staleAfter_s = o.staleMinutesNoThread * 60; tLastBeat = -Inf;
isShutDown = false;
diaryPrev = struct('on', false, 'file', '');
jobsDone = struct('jobId', {}, 'final', {}, 'wall_s', {});
inflight = struct('F', {}, 'job', {}, 'file', {}, 't0', {});
pool = [];
summary = struct('workerId', wid, 'stoppedBy', '', 'jobs', jobsDone);
% Ctrl+C / error guard. It must not be a nested function: by the time an onCleanup destructor runs, MATLAB has
% already destroyed this function's shared variables (isShutDown, jobNow, inflight). The guard works from disk instead:
% it requeues every job in jobs/running still owned by this worker id and marks its run interrupted. After a normal
% exit shutdown() has already done that, so the guard finds nothing. (Pool futures of an abnormal exit are not
% cancelled; their jobs are requeued and the re-run resumes from its stage checkpoints.)
cleaner = onCleanup(@() workerAbnormalExit(d, wid, stopFile)); %#ok<NASGU>
pool = ensurePool();
if strcmp(o.jobRunner, 'pool') && isempty(o.concurrentJobs), o.concurrentJobs = pool.NumWorkers; end
startHeartbeat();
state = 'idle';
beat(true);
recoverOwn();                % jobs left in jobs/running under this same workerId by an earlier, crashed incarnation
say('up: root %s | pool %s | runner %s | heartbeat %s, stale after %.0f s | stop with stopWorker() or by creating %s', ...
    o.root, poolText(), o.jobRunner, hbMode, staleAfter_s, stopFile);

while true
    beat(false);
    checkHeartbeatThread();
    stopping = isfile(stopFile);
    if strcmp(o.jobRunner, 'pool'), collectFutures(); end
    if stopping && isempty(inflight)
        summary.stoppedBy = 'stop file'; break
    end
    if nStarted >= o.maxJobs && isempty(inflight)
        summary.stoppedBy = 'maxJobs'; break
    end
    requeueStale();
    handleCancels();
    claimed = false;
    capacity = 1;
    if strcmp(o.jobRunner, 'pool'), capacity = o.concurrentJobs - numel(inflight); end
    if ~stopping && nStarted < o.maxJobs && capacity > 0
        [nextJob, nextFile] = claimNext();
        if ~isempty(nextJob)
            claimed = true;
            nStarted = nStarted + 1;
            if strcmp(o.jobRunner, 'client')
                runClient(nextJob, nextFile);
            else
                startFuture(nextJob, nextFile);
            end
        end
    end
    if ~claimed && isempty(inflight) && o.exitWhenIdle
        summary.stoppedBy = 'idle'; break
    end
    if ~claimed, pause(o.pollSeconds); end
end
summary.jobs = jobsDone;
say('stopping (%s) after %d job(s)', summary.stoppedBy, numel(jobsDone));
shutdown();                  % explicit on a normal exit; the onCleanup object covers Ctrl+C and errors

% ================================================================================================= nested
    function p = ensurePool()
        p = [];
        if strcmp(o.pool, 'none'), return, end
        wantThreads = strcmp(o.pool, 'threads');
        p = gcp('nocreate');
        if ~isempty(p)
            if isa(p, 'parallel.ThreadPool') ~= wantThreads
                if isa(p, 'parallel.ThreadPool'), other = 'threads'; else, other = 'processes'; end
                error('MRSolve:worker:pool', ['A %s is already open but opts.pool = ''%s''. Close it with ' ...
                    'delete(gcp(''nocreate'')), or start mrsolveWorker(struct(''pool'', ''%s'')).'], class(p), o.pool, other);
            end
            if ~isempty(o.numWorkers) && p.NumWorkers ~= o.numWorkers
                say('keeping the open pool of %d workers (opts.numWorkers = %d is ignored while it is open)', p.NumWorkers, o.numWorkers);
            end
        elseif wantThreads
            if isempty(o.numWorkers), p = parpool('Threads'); else, p = parpool('Threads', o.numWorkers); end
        else
            args = {processProfile()};
            if ~isempty(o.numWorkers), args{end + 1} = o.numWorkers; end
            p = parpool(args{:}, 'IdleTimeout', Inf);
        end
        if isprop(p, 'IdleTimeout') && ~isinf(p.IdleTimeout), p.IdleTimeout = Inf; end
    end

    function checkPool()
        if strcmp(o.pool, 'none'), return, end
        if isempty(pool) || ~isvalid(pool) || ~pool.Connected
            say('the pool is gone; starting a new one');
            pool = ensurePool();
        end
    end

    function startHeartbeat()
        if ~o.heartbeatThread
            hbMode = 'loop'; staleAfter_s = o.staleMinutesNoThread * 60; return
        end
        try
            hbF = parfeval(backgroundPool, @slHeartbeatLoop, 0, aliveFile, o.heartbeatSeconds);
            hbMode = 'thread'; staleAfter_s = o.staleMinutes * 60;
        catch ME
            hbMode = 'loop'; hbThreadError = ME.message; staleAfter_s = o.staleMinutesNoThread * 60;
            say(['WARNING: no heartbeat thread (%s). Heartbeats come only from the loop and stage boundaries; other ' ...
                'workers wait %.0f min before treating this one as dead.'], ME.message, staleAfter_s / 60);
        end
    end

    function checkHeartbeatThread()
        if ~strcmp(hbMode, 'thread'), return, end
        if any(strcmp(hbF.State, {'queued', 'running', 'pending'})), return, end
        msg = 'stopped';
        if ~isempty(hbF.Error), msg = hbF.Error.message; end
        hbMode = 'loop'; hbThreadError = msg; staleAfter_s = o.staleMinutesNoThread * 60;
        say('WARNING: the heartbeat thread ended (%s); falling back to loop heartbeats, stale limit %.0f min', msg, staleAfter_s / 60);
        beat(true);
    end

    function beat(force)
        [iso, unix_s] = slNow();
        if ~force && unix_s - tLastBeat < o.heartbeatSeconds, return, end
        ids = cell(1, numel(inflight));
        for k = 1:numel(inflight), ids{k} = inflight(k).job.jobId; end
        hb = struct('schema', 'MRSolve.worker/1', 'workerId', wid, 'host', host, 'pid', pid, 'root', o.root, ...
            'started', startIso, 'beat', iso, 'beatUnix', unix_s, 'state', state, 'jobId', jobNow, 'stage', stageNow, ...
            'inflight', {ids}, 'pool', poolText(), 'jobRunner', o.jobRunner, 'heartbeatMode', hbMode, ...
            'heartbeatThreadError', hbThreadError, 'staleAfter_s', staleAfter_s, 'jobsDone', numel(jobsDone));
        slJsonWrite(hbFile, hb);
        tLastBeat = unix_s;
    end

    function beatFromRecord(rec)
        k = find(strcmp({rec.stages.status}, 'running'), 1);
        if isempty(k), stageNow = ''; else, stageNow = rec.stages(k).name; end
        beat(false);
    end

    function t = poolText()
        if isempty(pool), t = 'none'; else, t = sprintf('%s x %d', class(pool), pool.NumWorkers); end
    end

    % --------------------------------------------------------------------------------------------- jobs
    function [job, file] = claimNext()
        job = []; file = '';
        l = dir(fullfile(d.queue, '*.job.json'));
        names = {l.name};
        t = nan(1, numel(names));             % FIFO by submit time (ms), not by name: ids tie within a second
        for k = 1:numel(names)
            jq = readJobIfThere(fullfile(d.queue, names{k}));
            if ~isempty(jq), t(k) = jq.submittedUnix; end
        end
        [~, order] = sortrows([t(:), (1:numel(names))']);
        names = names(order);
        for k = 1:numel(names)
            id = erase(names{k}, '.job.json');
            if isfile(cancelPath(id)), continue, end       % handleCancels moves it to jobs/cancelled
            src = fullfile(d.queue, names{k});
            dst = fullfile(d.running, names{k});
            if ~slMove(src, dst, false), continue, end      % another worker won the race
            j = readJob(dst);
            j.attempts = j.attempts + 1;
            j.workerId = wid;
            [j.claimed, j.claimedUnix] = slNow();
            j = addEvent(j, 'claimed', sprintf('attempt %d', j.attempts));
            if j.attempts > o.maxAttempts
                finishJob(j, dst, 'failed', sprintf('MRSolve:worker:attempts: claimed %d times (maxAttempts %d)', j.attempts, o.maxAttempts), 0);
                continue
            end
            slJsonWrite(dst, j);
            job = j; file = dst;
            say('claimed job %s (%s %s, attempt %d)', j.jobId, specLabel(j.spec), j.solveline, j.attempts);
            return
        end
    end

    function runClient(job, file)
        checkPool();
        jobNow = job.jobId; stageNow = ''; state = 'busy';
        beat(true);
        ro = runOptsFor(job);
        ro.pool = pool;
        ro.beatFn = @beatFromRecord;
        startDiary(job.runId);
        t0 = tic;
        err = '';
        try
            run = runSolveline(job.spec, job.solveline, ro);
            final = run.status;
        catch ME
            final = 'failed';
            err = sprintf('%s: %s', ME.identifier, ME.message);
            fprintf(2, '[MRSolve worker %s] job %s FAILED:\n%s\n', wid, job.jobId, getReport(ME, 'extended', 'hyperlinks', 'off'));
        end
        stopDiary();
        finishJob(job, file, final, err, toc(t0));
        jobNow = ''; stageNow = ''; state = 'idle';
        beat(true);
    end

    function startFuture(job, file)
        checkPool();
        ro = runOptsFor(job);
        ro.pool = [];
        ro.quiet = true;
        F = parfeval(pool, @runSolveline, 1, job.spec, job.solveline, ro);
        inflight(end + 1) = struct('F', F, 'job', job, 'file', file, 't0', tic);
        state = 'busy';
        beat(true);
    end

    function collectFutures()
        for k = numel(inflight):-1:1
            it = inflight(k);
            id = it.job.jobId;
            running = any(strcmp(it.F.State, {'pending', 'queued', 'running'}));
            if running && isfile(cancelPath(id))
                cancel(it.F);
                markRun(it.job.runId, 'cancelled', 'cancelled while running (pool future cancelled)');
                finishJob(it.job, it.file, 'cancelled', '', toc(it.t0));
                inflight(k) = [];
            elseif ~running
                err = '';
                if isempty(it.F.Error) && strcmp(it.F.State, 'finished')
                    run = fetchOutputs(it.F);
                    final = run.status;
                else
                    final = 'failed';
                    err = sprintf('pool future %s', it.F.State);
                    if ~isempty(it.F.Error), err = it.F.Error.message; end
                    markRun(it.job.runId, 'failed', err);
                end
                finishJob(it.job, it.file, final, err, toc(it.t0));
                inflight(k) = [];
            end
        end
        if isempty(inflight) && strcmp(state, 'busy'), state = 'idle'; beat(true); end
    end

    function ro = runOptsFor(job)
        ro = job.opts;
        if ~isstruct(ro) || isempty(fieldnames(ro)), ro = struct(); end
        ro.root = o.root;
        ro.runId = job.runId;
        ro.cancelFile = cancelPath(job.jobId);
        ro.job = struct('jobId', job.jobId, 'workerId', wid, 'attempt', job.attempts);
    end

    function finishJob(job, file, final, err, wall)
        if ~isfile(file)
            say('WARNING: job %s ended ''%s'' but its file is no longer in jobs/running (re-queued by another worker?); left as it is', job.jobId, final);
            return
        end
        switch final
            case {'done', 'gateFailed'}, folder = d.done;
            case 'cancelled', folder = d.cancelled;
            otherwise, folder = d.failed;
        end
        [job.finished, ~] = slNow();
        job.final = final;
        job.error = err;
        job = addEvent(job, 'finished', final);
        slJsonWrite(file, job);
        [~, nm, ext] = fileparts(file);
        slMove(file, fullfile(folder, [nm ext]), true);
        cf = cancelPath(job.jobId);
        if isfile(cf), delete(cf); end
        jobsDone(end + 1) = struct('jobId', job.jobId, 'final', final, 'wall_s', wall);
        say('job %s: %s in %.1f s%s', job.jobId, final, wall, ifText(~isempty(err), [' - ' err]));
    end

    function requeueStale()
        l = dir(fullfile(d.running, '*.job.json'));
        for k = 1:numel(l)
            f = fullfile(d.running, l(k).name);
            job = readJobIfThere(f);
            if isempty(job) || strcmp(job.workerId, wid), continue, end
            [stale, why] = isStale(job);
            if ~stale, continue, end
            if job.attempts >= o.maxAttempts
                job.final = 'failed';
                job.error = sprintf('MRSolve:worker:stale: %s, after %d attempt(s)', why, job.attempts);
                [job.finished, ~] = slNow();
                job = addEvent(job, 'failed', why);
                slJsonWrite(f, job);
                if slMove(f, fullfile(d.failed, l(k).name), true)
                    markRun(job.runId, 'failed', job.error);
                    say('job %s failed: %s', job.jobId, job.error);
                end
            else
                job = addEvent(job, 'requeued', why);
                old = job.workerId;
                job.workerId = '';
                slJsonWrite(f, job);
                if slMove(f, fullfile(d.queue, l(k).name), false)
                    markRun(job.runId, 'interrupted', sprintf('worker %s went silent (%s); job re-queued', old, why));
                    say('re-queued job %s: %s', job.jobId, why);
                end
            end
        end
    end

    function [stale, why] = isStale(job)
        [~, now_s] = slNow();
        last = job.claimedUnix;
        if isempty(last), last = 0; end
        limit = o.staleMinutes * 60;
        wf = fullfile(d.workers, [job.workerId '.heartbeat.json']);
        if isfile(wf)
            hb = slJsonRead(wf);
            if strcmp(hb.state, 'stopped')
                stale = true; why = sprintf('worker %s stopped without finishing it', job.workerId); return
            end
            last = max([last, hb.beatUnix, slFileTime(wf)]);
            if ~isempty(hb.staleAfter_s), limit = hb.staleAfter_s; end
        end
        last = max([last, slFileTime(fullfile(d.workers, [job.workerId '.alive']))]);
        stale = now_s - last > limit;
        why = sprintf('worker %s silent for %.0f s (limit %.0f s)', job.workerId, now_s - last, limit);
    end

    function handleCancels()
        l = dir(fullfile(d.jobs, '*.cancel'));
        for k = 1:numel(l)
            id = erase(l(k).name, '.cancel');
            q = fullfile(d.queue, [id '.job.json']);
            if isfile(q)
                dst = fullfile(d.cancelled, [id '.job.json']);
                if slMove(q, dst, true)
                    job = readJob(dst);
                    [job.finished, ~] = slNow();
                    job.final = 'cancelled';
                    job = addEvent(job, 'cancelled', 'cancelled before it started');
                    slJsonWrite(dst, job);
                    delete(fullfile(d.jobs, l(k).name));
                    say('job %s cancelled before it started', id);
                end
            elseif isfile(fullfile(d.done, [id '.job.json'])) || isfile(fullfile(d.failed, [id '.job.json'])) ...
                    || isfile(fullfile(d.cancelled, [id '.job.json']))
                delete(fullfile(d.jobs, l(k).name));    % the job finished first: the request is moot
            end
        end
    end

    function markRun(runId, status, msg)
        f = fullfile(d.runs, runId, 'run.json');
        if ~isfile(f), return, end
        rec = runRecordRead(f);
        if ~any(strcmp(rec.status, {'running', 'interrupted'})), return, end
        for k = 1:numel(rec.stages)
            if strcmp(rec.stages(k).status, 'running'), rec.stages(k).status = 'interrupted'; end
        end
        rec.status = status;
        rec.warnings{end + 1} = sprintf('set by worker %s: %s', wid, msg);
        if strcmp(status, 'failed') && isempty(rec.error.message)
            rec.error.identifier = 'MRSolve:worker';
            rec.error.message = msg;
        end
        [rec.finished, ~] = slNow();
        runRecordWrite(fileparts(f), rec);
    end

    function requeueOwn(id, note)
        f = fullfile(d.running, [id '.job.json']);
        job = readJobIfThere(f);
        if isempty(job), return, end
        job = addEvent(job, 'requeued', note);
        job.workerId = '';
        slJsonWrite(f, job);
        if slMove(f, fullfile(d.queue, [id '.job.json']), false)
            markRun(job.runId, 'interrupted', note);
            say('job %s moved back to the queue (%s)', id, note);
        end
    end

    function recoverOwn()
        l = dir(fullfile(d.running, '*.job.json'));
        for k = 1:numel(l)
            job = readJobIfThere(fullfile(d.running, l(k).name));
            if ~isempty(job) && strcmp(job.workerId, wid)
                requeueOwn(job.jobId, 'left running by an earlier run of this worker id');
            end
        end
    end

    function shutdown()
        if isShutDown, return, end
        isShutDown = true;
        state = 'stopping';
        stopDiary();
        if ~isempty(jobNow)
            requeueOwn(jobNow, 'worker stopped mid-job (Ctrl+C or error); resumes from its stage checkpoints');
            jobNow = '';
        end
        for k = 1:numel(inflight)
            cancel(inflight(k).F);
            requeueOwn(inflight(k).job.jobId, 'worker stopped while the job ran on the pool');
        end
        inflight = inflight([]);
        if ~isempty(hbF), cancel(hbF); end
        state = 'stopped';
        beat(true);
        if isfile(stopFile), delete(stopFile); end
    end

    function startDiary(runId)
        if ~o.diary, return, end
        diaryPrev = struct('on', strcmp(get(0, 'Diary'), 'on'), 'file', get(0, 'DiaryFile'));
        dd = fullfile(d.runs, runId);
        if ~isfolder(dd), mkdir(dd); end
        diary(fullfile(dd, 'console.log'));
        diary('on');
    end

    function stopDiary()
        if ~o.diary || ~strcmp(get(0, 'Diary'), 'on'), return, end
        diary('off');
        if diaryPrev.on, diary(diaryPrev.file); diary('on'); end
    end

    function p = cancelPath(id)
        p = fullfile(d.jobs, [id '.cancel']);
    end

    function job = addEvent(job, event, note)
        [iso, ~] = slNow();
        ev = struct('event', event, 'time', iso, 'workerId', wid, 'note', note);
        job.history = [job.history; ev];
    end

    function say(fmt, varargin)
        if o.quiet, return, end
        [iso, ~] = slNow();
        fprintf(['[MRSolve worker %s %s] ' fmt '\n'], wid, iso(12:19), varargin{:});
    end
end

% ================================================================================================= local functions
function o = parseOpts(opts)
if ~isstruct(opts) || ~isscalar(opts), error('MRSolve:worker:opts', 'mrsolveWorker: opts must be a scalar struct.'); end
o = struct('root', slRoot(), 'pool', 'processes', 'numWorkers', [], 'jobRunner', 'client', 'concurrentJobs', [], ...
    'pollSeconds', 2, 'heartbeatSeconds', 10, 'heartbeatThread', true, 'staleMinutes', 3, 'staleMinutesNoThread', 120, ...
    'maxAttempts', 3, 'maxJobs', Inf, 'exitWhenIdle', false, 'diary', true, 'quiet', false, 'workerId', '');
bad = setdiff(fieldnames(opts), fieldnames(o));
if ~isempty(bad)
    error('MRSolve:worker:opts', 'mrsolveWorker: unknown option(s) %s. Known: %s.', strjoin(bad, ', '), strjoin(fieldnames(o), ', '));
end
for f = fieldnames(opts)'
    o.(f{1}) = opts.(f{1});
end
o.root = char(o.root); o.pool = char(o.pool); o.jobRunner = char(o.jobRunner); o.workerId = char(o.workerId);
if ~any(strcmp(o.pool, {'processes', 'threads', 'none'}))
    error('MRSolve:worker:opts', 'opts.pool must be ''processes'', ''threads'' or ''none''.');
end
if ~any(strcmp(o.jobRunner, {'client', 'pool'}))
    error('MRSolve:worker:opts', 'opts.jobRunner must be ''client'' or ''pool''.');
end
if strcmp(o.jobRunner, 'pool') && ~strcmp(o.pool, 'processes')
    error('MRSolve:worker:opts', 'jobRunner ''pool'' needs pool ''processes'' (runSolveline uses Java, which thread workers lack).');
end
if strcmp(o.jobRunner, 'client'), o.concurrentJobs = 1; end
for f = {'pollSeconds', 'heartbeatSeconds', 'staleMinutes', 'staleMinutesNoThread', 'maxAttempts', 'maxJobs'}
    v = o.(f{1});
    if ~isnumeric(v) || ~isscalar(v) || ~(v >= 0)
        error('MRSolve:worker:opts', 'opts.%s must be a non-negative number.', f{1});
    end
end
if o.staleMinutes * 60 < 3 * o.heartbeatSeconds
    error('MRSolve:worker:opts', 'opts.staleMinutes (%.2f min) must be at least 3 heartbeat periods (%.0f s).', o.staleMinutes, 3 * o.heartbeatSeconds);
end
if ~isempty(o.workerId) && isempty(regexp(o.workerId, '^[A-Za-z0-9_-]+$', 'once'))
    error('MRSolve:worker:opts', 'opts.workerId may contain letters, digits, ''-'' and ''_'' only.');
end
o.heartbeatThread = logical(o.heartbeatThread); o.exitWhenIdle = logical(o.exitWhenIdle);
o.diary = logical(o.diary); o.quiet = logical(o.quiet);
end

function prof = processProfile()
% the local process cluster profile: 'Processes' from R2022b, 'local' before
prof = 'local';
if exist('isMATLABReleaseOlderThan', 'file') && ~isMATLABReleaseOlderThan('R2022b'), prof = 'Processes'; end
end

function job = readJob(file)
job = slJsonRead(file);
h = job.history;
if isempty(h)
    h = struct('event', {}, 'time', {}, 'workerId', {}, 'note', {});
elseif iscell(h)
    h = vertcat(h{:});
end
job.history = reshape(h, [], 1);
if isempty(job.claimedUnix), job.claimedUnix = 0; end
if ~ischar(job.workerId), job.workerId = ''; end
end

function job = readJobIfThere(file)
% [] when the file vanished (another worker moved it between our dir() and our read)
job = [];
if ~isfile(file), return, end
try
    job = readJob(file);
catch ME
    if isfile(file), rethrow(ME); end
end
end

function t = specLabel(spec)
if ischar(spec), t = spec; elseif isfield(spec, 'id'), t = char(spec.id); else, t = '<spec struct>'; end
end

function t = ifText(c, s)
if c, t = s; else, t = ''; end
end

function workerAbnormalExit(d, wid, stopFile)
% onCleanup target of mrsolveWorker (see the comment where it is set). Never throws: a destructor must not.
try
    l = dir(fullfile(d.running, '*.job.json'));
    for k = 1:numel(l)
        f = fullfile(d.running, l(k).name);
        job = readJobIfThere(f);
        if isempty(job) || ~strcmp(job.workerId, wid), continue, end
        note = 'worker exited abnormally (Ctrl+C or error); resumes from its stage checkpoints';
        [iso, ~] = slNow();
        job.history = [job.history; struct('event', 'requeued', 'time', iso, 'workerId', wid, 'note', note)];
        job.workerId = '';
        slJsonWrite(f, job);
        if slMove(f, fullfile(d.queue, l(k).name), false)
            rf = fullfile(d.runs, job.runId, 'run.json');
            if isfile(rf)
                rec = runRecordRead(rf);
                if strcmp(rec.status, 'running')
                    for j = 1:numel(rec.stages)
                        if strcmp(rec.stages(j).status, 'running'), rec.stages(j).status = 'interrupted'; end
                    end
                    rec.status = 'interrupted';
                    rec.warnings{end + 1} = sprintf('set by worker %s: %s', wid, note);
                    [rec.finished, ~] = slNow();
                    runRecordWrite(fileparts(rf), rec);
                end
            end
        end
    end
    if isfile(stopFile), delete(stopFile); end
catch err
    warning('MRSolve:workerExit', 'Worker %s cleanup failed: %s', wid, err.message);
end
end
