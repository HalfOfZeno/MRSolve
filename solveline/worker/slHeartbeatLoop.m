function slHeartbeatLoop(aliveFile, period_s)
%SLHEARTBEATLOOP Liveness thread of mrsolveWorker: touch aliveFile every period_s seconds, forever (until cancelled).
%
%   parfeval(backgroundPool, @slHeartbeatLoop, 0, aliveFile, period_s)
%
% Runs on a backgroundPool THREAD of the worker's own MATLAB process, so it keeps beating while the client is busy
% inside a long stage, and stops when that process dies - exactly the signal other workers need to tell "busy" from
% "dead". Only the file's modification time matters (slFileTime).
% Thread workers have no Java, so this uses plain file I/O only. A write failure is an ERROR: the future ends, and
% mrsolveWorker sees it and falls back to loop heartbeats with the longer stale limit.
while true
    fid = fopen(aliveFile, 'w');
    if fid < 0
        error('MRSolve:heartbeat', 'Cannot write the liveness file %s.', aliveFile);
    end
    fprintf(fid, 'alive\n');            % the modification time is the signal; keep the thread code minimal
    fclose(fid);
    pause(period_s);
end
end
