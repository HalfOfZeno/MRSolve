function files = stopWorker(opts)
%STOPWORKER Ask MRSolve job-queue workers to stop gracefully (each finishes the job in hand, then exits).
%
%   files = stopWorker()                                 every worker under slRoot() that is not 'stopped'
%   files = stopWorker(struct('root', R, 'workerId', W)) one worker
%
% Writes <root>/jobs/workers/<workerId>.stop; the worker deletes it when it exits. Returns at once (cellstr of the
% stop files written). To stop at once instead, press Ctrl+C in the worker's MATLAB: the job in hand goes back to the
% queue and resumes from its stage checkpoints on the next start.
if nargin < 1 || isempty(opts), opts = struct(); end
root = slRoot(); wid = '';
if isfield(opts, 'root'), root = char(opts.root); end
if isfield(opts, 'workerId'), wid = char(opts.workerId); end
d = slJobDirs(root);
if isempty(wid)
    l = dir(fullfile(d.workers, '*.heartbeat.json'));
    ids = {};
    for k = 1:numel(l)
        hb = slJsonRead(fullfile(d.workers, l(k).name));
        if ~strcmp(hb.state, 'stopped'), ids{end + 1} = hb.workerId; end %#ok<AGROW>
    end
else
    if ~isfile(fullfile(d.workers, [wid '.heartbeat.json']))
        error('MRSolve:worker:unknown', 'No worker %s under %s.', wid, d.workers);
    end
    ids = {wid};
end
files = cell(1, numel(ids));
[iso, ~] = slNow();
for k = 1:numel(ids)
    files{k} = slJsonWrite(fullfile(d.workers, [ids{k} '.stop']), struct('workerId', ids{k}, 'requested', iso));
end
end
