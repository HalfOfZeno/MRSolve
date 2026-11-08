function rec = runRecordCreate(runId, which, spec, rows, selected, info)
%RUNRECORDCREATE A new MRSolve run record (the in-memory form of runs/<runId>/run.json), schema 'MRSolve.run/1'.
%
%   rec = runRecordCreate(runId, which, spec, rows, selected, info)
%     runId     slNewId() form 'yyyyMMddTHHmmss_xxxxxx'
%     which     solveline name
%     spec      resolved spec (runSolveline>resolveSpec): .kind .id .hash .file .header
%     rows      stage rows of the solveline (solvelineStages(which))
%     selected  logical, one per row: the stages this run executes (the others are recorded as 'skipped')
%     info      .codeRoot (git is asked about this checkout), .opts (JSON-safe copy of the run options), .job (struct,
%               may be empty), .pool (parallel pool object or []), .requireGit (logical)
%
% RECORD (units: s; times ISO 8601 UTC)
%   .schema 'MRSolve.run/1'  .runId  .solveline  .status  'running' | 'done' | 'failed' | 'gateFailed' | 'cancelled' |
%                                                         'interrupted'
%   .created .started .finished  .wall_s
%   .attempt (1, 2, ... when a re-queued job resumes)  .attempts (summaries of the earlier attempts)
%   .spec    .kind ('name' | 'struct') .id .hash .file .header {id, parent, reason, status}
%   .ctx     .name .hash of the scoring context (filled by the stage that resolves it; '' until then)
%   .codeVersion .gitRev (git rev-parse HEAD) .dirty (tracked or untracked changes outside runs/ and jobs/)
%                .dirtyFiles (first 50 porcelain lines) .gitError ('' when git answered) .codeRoot
%   .machine .host .computer .matlab .release .numCores .maxCompThreads .pid .physicalMemory_GB (Windows; NaN else)
%            .pool {type, numWorkers} ('none', 0 without a pool)
%   .job     .jobId .workerId .attempt (empty strings for a direct, in-session run)
%   .opts    JSON-safe copy of the run options (large values summarised, function handles as text)
%   .stages  1 x N, one per row of the solveline, see runRecordStage
%   .warnings cellstr  .error {identifier, message, stage, report}
rec = struct();
rec.schema = 'MRSolve.run/1';
rec.runId = runId;
rec.solveline = which;
rec.status = 'running';
[now_iso, ~] = slNow();
rec.created = now_iso;
rec.started = now_iso;
rec.finished = '';
rec.wall_s = NaN;
rec.attempt = 1;
rec.attempts = {};
rec.spec = struct('kind', spec.kind, 'id', spec.id, 'hash', spec.hash, 'file', spec.file, 'header', spec.header);
rec.ctx = struct('name', '', 'hash', '');
rec.codeVersion = gitVersion(info.codeRoot, info.requireGit);
rec.machine = machineInfo(info.pool);
job = struct('jobId', '', 'workerId', '', 'attempt', 0);
if isstruct(info.job) && ~isempty(fieldnames(info.job))
    for f = intersect(fieldnames(info.job), fieldnames(job))'
        job.(f{1}) = info.job.(f{1});
    end
end
rec.job = job;
rec.opts = info.opts;
st = runRecordStage(rows(1));
st = repmat(st, 1, numel(rows));
for k = 1:numel(rows)
    st(k) = runRecordStage(rows(k));
    if ~selected(k), st(k).status = 'skipped'; end
    st(k).selected = logical(selected(k));
end
rec.stages = st;
rec.warnings = {};
rec.error = struct('identifier', '', 'message', '', 'stage', '', 'report', '');
if ~isempty(rec.codeVersion.gitError)
    rec.warnings{end + 1} = ['code version unknown: ' rec.codeVersion.gitError];
end
end

% ------------------------------------------------------------------------------------------------- git
function v = gitVersion(codeRoot, requireGit)
v = struct('gitRev', '', 'dirty', [], 'dirtyFiles', {{}}, 'gitError', '', 'codeRoot', codeRoot);
[s1, r] = system(sprintf('git -C "%s" rev-parse HEAD 2>&1', codeRoot));
r = strtrim(r);
if s1 ~= 0 || isempty(regexp(r, '^[0-9a-f]{40}$', 'once'))
    v.gitError = sprintf('git rev-parse HEAD failed in %s (status %d): %s', codeRoot, s1, r);
else
    v.gitRev = r;
    [s2, d] = system(sprintf('git -C "%s" status --porcelain --untracked-files=normal -- . ":(exclude)runs" ":(exclude)jobs" 2>&1', codeRoot));
    if s2 ~= 0
        v.gitError = sprintf('git status failed in %s (status %d): %s', codeRoot, s2, strtrim(d));
    else
        lines = regexp(strtrim(d), '\r?\n', 'split');
        lines = lines(~cellfun(@isempty, lines));
        v.dirty = ~isempty(lines);
        v.dirtyFiles = lines(1:min(end, 50));
    end
end
if requireGit && ~isempty(v.gitError)
    error('MRSolve:git', 'opts.requireGit is set and the code version is unknown: %s', v.gitError);
end
end

% ------------------------------------------------------------------------------------------------- machine
function m = machineInfo(pool)
m = struct();
m.host = char(java.net.InetAddress.getLocalHost().getHostName());
m.computer = computer();
m.matlab = version();
m.release = version('-release');
m.numCores = feature('numcores');
m.maxCompThreads = maxNumCompThreads();
m.pid = feature('getpid');
m.physicalMemory_GB = NaN;
if ispc
    [~, sys] = memory();
    m.physicalMemory_GB = sys.PhysicalMemory.Total / 2^30;
end
m.pool = struct('type', 'none', 'numWorkers', 0);
if ~isempty(pool)
    m.pool = struct('type', class(pool), 'numWorkers', pool.NumWorkers);
end
end
