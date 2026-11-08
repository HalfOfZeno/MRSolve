function st = jobStatus(jobId, opts)
%JOBSTATUS State of an MRSolve job and its run, read from the job file, run.json and the worker heartbeat (fast: JSON
% reads only, no compute; safe to call from an MCP session at any time).
%
%   st  = jobStatus(jobId)
%   st  = jobStatus(jobId, struct('root', R))
%   lst = jobStatus()                     every job under the root, newest first (opts.limit, default 50)
%   lst = jobStatus('', struct('root', R, 'limit', 10))
%
% OUTPUT st (units: s)
%   .jobId .state     'queued' | 'running' | 'done' | 'gateFailed' | 'failed' | 'cancelled'  (for a finished job the
%                     run's own status when its run.json exists)
%   .cancelRequested  a cancel file exists and the job has not finished
%   .spec (id text) .solveline .submitted .attempts .workerId
%   .worker           .alive (heartbeat younger than its declared stale limit) .heartbeatAge_s .state .stage
%   .runStatus        run.json status ('' before the run starts)
%   .stage            the stage running now, or the last stage that ran
%   .progress         .fraction .message of that stage
%   .stages           1 x N struct .name .status .wall_s (compact copy of run.json)
%   .error            job / run error message ('' when none)
%   .message          one line for a human
%   .jobFile .runFile
% An unknown jobId is an ERROR (MRSolve:job:unknown).
if nargin < 2 || isempty(opts), opts = struct(); end
root = slRoot(); limit = 50;
if isfield(opts, 'root'), root = char(opts.root); end
if isfield(opts, 'limit'), limit = opts.limit; end
d = slJobDirs(root);
if nargin < 1 || isempty(jobId)
    st = listAll(d, root, limit); return
end
jobId = char(jobId);
folders = {'queue', 'queued'; 'running', 'running'; 'done', 'done'; 'failed', 'failed'; 'cancelled', 'cancelled'};
jobFile = ''; state = '';
for k = 1:size(folders, 1)
    f = fullfile(d.(folders{k, 1}), [jobId '.job.json']);
    if isfile(f), jobFile = f; state = folders{k, 2}; break, end
end
if isempty(jobFile)
    % a job file is moved between folders by one atomic rename; look once more in case we raced it
    pause(0.05);
    for k = 1:size(folders, 1)
        f = fullfile(d.(folders{k, 1}), [jobId '.job.json']);
        if isfile(f), jobFile = f; state = folders{k, 2}; break, end
    end
end
if isempty(jobFile)
    error('MRSolve:job:unknown', 'No job %s under %s.', jobId, d.jobs);
end
st = describe(jobFile, state, d, root);
end

% -------------------------------------------------------------------------------------------------
function st = describe(jobFile, state, d, ~)
job = slJsonRead(jobFile);
st = struct('jobId', job.jobId, 'state', state, 'cancelRequested', false, 'spec', specText(job.spec), ...
    'solveline', job.solveline, 'submitted', job.submitted, 'attempts', job.attempts, 'workerId', job.workerId, ...
    'worker', struct('alive', false, 'heartbeatAge_s', NaN, 'state', '', 'stage', ''), 'runStatus', '', ...
    'stage', '', 'progress', struct('fraction', NaN, 'message', ''), 'stages', struct('name', {}, 'status', {}, 'wall_s', {}), ...
    'error', char(job.error), 'message', '', 'jobFile', jobFile, 'runFile', fullfile(d.runs, job.runId, 'run.json'));
st.cancelRequested = any(strcmp(state, {'queued', 'running'})) && isfile(fullfile(d.jobs, [job.jobId '.cancel']));
if ~isempty(job.workerId)
    st.worker = workerState(d, job.workerId);
end
if isfile(st.runFile)
    rec = runRecordRead(st.runFile);
    st.runStatus = rec.status;
    st.stages = struct('name', {rec.stages.name}, 'status', {rec.stages.status}, 'wall_s', {rec.stages.wall_s});
    k = find(strcmp({rec.stages.status}, 'running'), 1);
    if isempty(k)
        k = find(~ismember({rec.stages.status}, {'pending', 'skipped', 'notRun'}), 1, 'last');
    end
    if ~isempty(k)
        st.stage = rec.stages(k).name;
        st.progress = struct('fraction', rec.stages(k).progress.fraction, 'message', rec.stages(k).progress.message);
    end
    if ~isempty(rec.error.message), st.error = rec.error.message; end
    if any(strcmp(state, {'done', 'failed', 'cancelled'})) && ~strcmp(rec.status, 'running')
        st.state = rec.status;
    end
end
switch st.state
    case 'queued'
        st.message = sprintf('queued since %s (attempts so far: %d)', st.submitted, st.attempts);
    case 'running'
        if st.worker.alive
            st.message = sprintf('running on %s, stage %s (%s)', st.workerId, st.stage, st.progress.message);
        else
            st.message = sprintf(['running on %s, but its heartbeat is %.0f s old: the worker looks dead; the next ' ...
                'worker scan re-queues the job'], st.workerId, st.worker.heartbeatAge_s);
        end
    otherwise
        st.message = sprintf('%s (run status %s)%s', st.state, st.runStatus, errText(st.error));
end
if st.cancelRequested, st.message = [st.message ' - cancel requested']; end
end

function w = workerState(d, wid)
w = struct('alive', false, 'heartbeatAge_s', NaN, 'state', 'unknown', 'stage', '');
hbFile = fullfile(d.workers, [wid '.heartbeat.json']);
last = slFileTime(fullfile(d.workers, [wid '.alive']));
limit = NaN;
if isfile(hbFile)
    hb = slJsonRead(hbFile);
    last = max([last, slFileTime(hbFile), hb.beatUnix]);
    limit = hb.staleAfter_s;
    w.state = hb.state;
    w.stage = hb.stage;
end
[~, now_s] = slNow();
w.heartbeatAge_s = now_s - last;
w.alive = isfinite(w.heartbeatAge_s) && w.heartbeatAge_s <= limit && ~strcmp(w.state, 'stopped');
end

function lst = listAll(d, root, limit)
names = {}; folders = {}; states = {};
map = struct('queue', 'queued', 'running', 'running', 'done', 'done', 'failed', 'failed', 'cancelled', 'cancelled');
for f = fieldnames(map)'
    l = dir(fullfile(d.(f{1}), '*.job.json'));
    names = [names, {l.name}]; %#ok<AGROW>
    folders = [folders, {l.folder}]; %#ok<AGROW>
    states = [states, repmat({map.(f{1})}, 1, numel(l))]; %#ok<AGROW>
end
lst = [];
if isempty(names), return, end
[~, order] = sort(names);
order = fliplr(order);                       % ids start with the UTC submit time: newest first
order = order(1:min(end, limit));
for k = order
    s = describe(fullfile(folders{k}, names{k}), states{k}, d, root);
    if isempty(lst), lst = s; else, lst(end + 1) = s; end %#ok<AGROW>
end
end

function t = specText(spec)
if ischar(spec), t = spec;
elseif isstruct(spec) && isfield(spec, 'id'), t = char(spec.id);
elseif isstruct(spec) && isfield(spec, 'header') && isfield(spec.header, 'id'), t = char(spec.header.id);
else, t = '<spec struct>';
end
end

function t = errText(e)
if isempty(e), t = ''; else, t = [': ' e]; end
end
