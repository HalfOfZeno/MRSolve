function file = cancelJob(jobId, opts)
%CANCELJOB Ask for a queued or running MRSolve job to be cancelled (writes <root>/jobs/<jobId>.cancel).
%
%   file = cancelJob(jobId)
%   file = cancelJob(jobId, struct('root', R, 'reason', 'wrong spec'))
%
% A queued job is moved to jobs/cancelled by the worker's next scan without running. A running job stops at its next
% stage boundary or rc.checkCancel() call (client runner), or at once (pool runner: the future is cancelled); its
% run.json then says 'cancelled'. A job that already finished is an ERROR (MRSolve:job:finished); an unknown id is an
% ERROR (MRSolve:job:unknown). Returns at once.
if nargin < 2 || isempty(opts), opts = struct(); end
root = slRoot(); reason = '';
if isfield(opts, 'root'), root = char(opts.root); end
if isfield(opts, 'reason'), reason = char(opts.reason); end
s = jobStatus(jobId, struct('root', root));
if ~any(strcmp(s.state, {'queued', 'running'}))
    error('MRSolve:job:finished', 'Job %s is already %s; nothing to cancel.', jobId, s.state);
end
d = slJobDirs(root);
[iso, ~] = slNow();
file = slJsonWrite(fullfile(d.jobs, [jobId '.cancel']), struct('jobId', jobId, 'requested', iso, 'reason', reason));
end
