function jobId = submitJob(specOrName, which, opts)
%SUBMITJOB Queue a solveline run for the MRSolve job-queue worker and return at once (no compute, well under 1 s).
%
%   jobId = submitJob('MR002F', 'derive')
%   jobId = submitJob('MR002F', 'derive', struct('stages', {{'score'}}, 'stageOpts', ...
%               struct('score', struct('fidelity', 'legacy', 'ctx', 'FS2027_ctx_v2_legacyFSG26'))))
%   jobId = submitJob(..., struct(..., 'root', R))      queue under run root R (default slRoot())
%
% This is the call an MCP / interactive session makes: it writes <root>/jobs/queue/<jobId>.job.json (atomically, so a
% worker never reads half a file) and returns. A worker started with mrsolveWorker() in a MATLAB the user keeps open
% claims it, runs runSolveline(specOrName, which, opts) and writes <root>/runs/<jobId>/run.json. Follow it with
% jobStatus(jobId); cancel it with cancelJob(jobId).
%
% INPUTS
%   specOrName, which   as runSolveline (a spec struct is allowed but goes through JSON: its hash is computed by the
%                       worker on the decoded struct)
%   opts                runSolveline options that fit in JSON: stages, stageOpts, registry, cache, stopOnGateFail,
%                       requireGit, specDir, quiet, writeEvery_s, plus .root (where the queue is; not forwarded - the
%                       worker uses its own root). Worker-only options (pool, cancelFile, beatFn, job, runId,
%                       codeRoot) are an ERROR here. Values must survive jsonencode -> jsondecode (no function
%                       handles, objects or context structs: name contexts by their name).
% OUTPUT
%   jobId   = the run id of the future run ('yyyyMMddTHHmmss_xxxxxx'): runs/<jobId>/run.json once it starts
%
% It validates what it can without compute (solveline and stage names against the registry) and errors loudly on
% anything else; it never hashes code, reads specs or calls git.
if nargin < 2
    error('MRSolve:args', 'submitJob(specOrName, which[, opts])');
end
if nargin < 3 || isempty(opts), opts = struct(); end
if ~isstruct(opts) || ~isscalar(opts), error('MRSolve:opts', 'submitJob: opts must be a scalar struct.'); end
root = slRoot();
if isfield(opts, 'root')
    root = char(opts.root);
    opts = rmfield(opts, 'root');
end
allowed = {'stages', 'stageOpts', 'registry', 'cache', 'stopOnGateFail', 'requireGit', 'specDir', 'quiet', 'writeEvery_s'};
bad = setdiff(fieldnames(opts), allowed);
if ~isempty(bad)
    error('MRSolve:opts', 'submitJob: option(s) %s cannot go into a job file (allowed: %s, root).', strjoin(bad, ', '), strjoin(allowed, ', '));
end
if isstring(which) && isscalar(which), which = char(which); end
if ~ischar(which) || isempty(which), error('MRSolve:args', 'submitJob: which must be a solveline name.'); end
if isstring(specOrName) && isscalar(specOrName), specOrName = char(specOrName); end
if ~(ischar(specOrName) || (isstruct(specOrName) && isscalar(specOrName)))
    error('MRSolve:spec', 'submitJob: specOrName must be a spec name or a scalar spec struct.');
end
registry = 'solvelineStages';
if isfield(opts, 'registry'), registry = char(opts.registry); end
rows = feval(registry, which);              % errors on an unknown solveline
names = {rows.name};
if isfield(opts, 'stages')
    st = opts.stages; if ischar(st) || isstring(st), st = cellstr(st); end
    unknown = setdiff(st, names);
    if ~isempty(unknown)
        error('MRSolve:stages', 'submitJob: unknown stage(s) %s for %s (stages: %s).', strjoin(unknown, ', '), which, strjoin(names, ', '));
    end
end
if isfield(opts, 'stageOpts')
    unknown = setdiff(fieldnames(opts.stageOpts), names);
    if ~isempty(unknown)
        error('MRSolve:stageOpts', 'submitJob: stageOpts names stage(s) %s that %s does not have.', strjoin(unknown, ', '), which);
    end
end
d = slJobDirs(root, true);
jobId = slNewId();
while isfile(fullfile(d.queue, [jobId '.job.json'])) || isfolder(fullfile(d.runs, jobId))
    pause(0.01); jobId = slNewId();
end
[iso, unix_s] = slNow();
job = struct();
job.schema = 'MRSolve.job/1';
job.jobId = jobId;
job.runId = jobId;
job.spec = specOrName;
job.solveline = which;
job.opts = opts;
job.submitted = iso;
job.submittedUnix = unix_s;
job.attempts = 0;
job.workerId = '';
job.claimed = '';
job.claimedUnix = 0;
job.finished = '';
job.final = '';
job.error = '';
job.history = struct('event', 'submitted', 'time', iso, 'workerId', '', 'note', '');
try
    txt = jsonencode(job);
    jsondecode(txt);
catch ME
    error('MRSolve:opts', 'submitJob: the job does not survive JSON (%s). Use names for contexts and specs, no function handles.', ME.message);
end
slJsonWrite(fullfile(d.queue, [jobId '.job.json']), job);
end
