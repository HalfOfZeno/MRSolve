function d = slJobDirs(root, create)
%SLJOBDIRS Folders of the MRSolve job queue under a run root.
%
%   d = slJobDirs(root)          paths only
%   d = slJobDirs(root, true)    also create them
%
%   d.jobs       <root>/jobs                  <jobId>.cancel files (cancel requests) live here
%   d.queue      <root>/jobs/queue            <jobId>.job.json waiting; claimed FIFO by file name (= submit time)
%   d.running    <root>/jobs/running          claimed by a worker (atomic rename from queue)
%   d.done       <root>/jobs/done             finished; the run status (done | gateFailed) is in run.json
%   d.failed     <root>/jobs/failed           the run errored, or the job went stale too often
%   d.cancelled  <root>/jobs/cancelled
%   d.workers    <root>/jobs/workers          <workerId>.heartbeat.json, <workerId>.alive, <workerId>.stop
%   d.runs       <root>/runs                  run records (runs/<runId>/run.json) and the stage cache (runs/_cache)
% A job's state IS the folder its file is in; every state change is one atomic rename (slMove).
if nargin < 2, create = false; end
d = struct();
d.jobs = fullfile(root, 'jobs');
d.queue = fullfile(d.jobs, 'queue');
d.running = fullfile(d.jobs, 'running');
d.done = fullfile(d.jobs, 'done');
d.failed = fullfile(d.jobs, 'failed');
d.cancelled = fullfile(d.jobs, 'cancelled');
d.workers = fullfile(d.jobs, 'workers');
d.runs = fullfile(root, 'runs');
if create
    for f = fieldnames(d)'
        if ~isfolder(d.(f{1})), mkdir(d.(f{1})); end
    end
end
end
