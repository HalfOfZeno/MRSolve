% mrq_server.m - Claude's own MATLAB instance for the MR003 work (18 Nov 2026, SHADOW runs/_dev/mrq).
% The MATLAB session behind the MCP link is used by another chat, so this batch process does the FSAE work instead:
% it runs the command files dropped in <Q>\in (oldest first) in its own base workspace - variables persist from one
% command to the next - and writes the command-window text to <Q>\out\<name>.txt. Finished commands move to <Q>\done.
% Stop: a command that sets mrqStop = true, or 10 h without a command. One server per queue folder (heartbeat.txt).
mrqQ = getenv('MRQ_DIR'); if isempty(mrqQ), mrqQ = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mrq'; end
mrqIn = fullfile(mrqQ, 'in'); mrqOut = fullfile(mrqQ, 'out'); mrqDone = fullfile(mrqQ, 'done');
if ~isfolder(mrqIn), mkdir(mrqIn); end
if ~isfolder(mrqOut), mkdir(mrqOut); end
if ~isfolder(mrqDone), mkdir(mrqDone); end
mrqHb = fullfile(mrqQ, 'heartbeat.txt'); mrqAlive = false;
if isfile(mrqHb)
    mrqI = dir(mrqHb); mrqAge = (now - mrqI.datenum) * 86400; mrqW = strtrim(fileread(mrqHb));
    mrqAlive = (startsWith(mrqW, 'busy') && mrqAge < 3 * 3600) || (~startsWith(mrqW, 'stopped') && mrqAge < 20);
end
if mrqAlive
    fprintf('another mrq server is alive on %s - exiting\n', mrqQ);
else
    cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup;
    addpath(fullfile(pwd, 'runs', '_dev', 'frame')); addpath(fullfile(pwd, 'runs', '_dev', 'frame2'), '-begin');
    mrqStop = false; mrqIdle = tic; mrqBeat = tic; mrqN = 0; mrqPid = feature('getpid');
    writelines(sprintf('idle %s pid %d done %d (started)', datetime('now'), mrqPid, mrqN), mrqHb);
    while ~mrqStop
        mrqL = dir(fullfile(mrqIn, '*.m'));
        if isempty(mrqL)
            if toc(mrqBeat) > 5, writelines(sprintf('idle %s pid %d done %d', datetime('now'), mrqPid, mrqN), mrqHb); mrqBeat = tic; end
            if toc(mrqIdle) > 36000, break, end
            pause(0.4); continue
        end
        [~, mrqK] = min([mrqL.datenum]); mrqF = fullfile(mrqIn, mrqL(mrqK).name); [~, mrqNm] = fileparts(mrqF); pause(0.4);
        mrqCode = fileread(mrqF); writelines(sprintf('busy %s pid %d running %s', datetime('now'), mrqPid, mrqNm), mrqHb);
        mrqT = tic;
        mrqTxt = evalc('try, eval(mrqCode); catch mrqE, fprintf(''MRQ ERROR: %s\n'', getReport(mrqE, ''extended'', ''hyperlinks'', ''off'')); end');
        mrqTxt = sprintf('%s\n[mrq %s: %.1f s, finished %s]\n', mrqTxt, mrqNm, toc(mrqT), datetime('now'));
        mrqFid = fopen(fullfile(mrqOut, [mrqNm '.tmp']), 'w'); fwrite(mrqFid, mrqTxt); fclose(mrqFid);
        movefile(fullfile(mrqOut, [mrqNm '.tmp']), fullfile(mrqOut, [mrqNm '.txt']), 'f');
        movefile(mrqF, fullfile(mrqDone, mrqL(mrqK).name), 'f');
        mrqN = mrqN + 1; mrqIdle = tic; mrqBeat = tic;
        writelines(sprintf('idle %s pid %d done %d', datetime('now'), mrqPid, mrqN), mrqHb);
    end
    writelines(sprintf('stopped %s pid %d done %d', datetime('now'), mrqPid, mrqN), mrqHb);
end
