% i001 (20 Nov 2026): install the demo code of runs\_dev\dash2\code into the repo, approved by the user as relayed by the coordinator
% ("Install it given that it's optimal and functional"), after g001 passed (shadow tests, rule V, tests\app with the shadow first, every page).
% 1 wait until the mhb queue is idle (its jobs call runSolveline -> stageViews)  2 back up every file that will be replaced
% 3 install  4 tests\app + page checks on the TRACKED code only  5 on any failure: restore the backups, park the new files  6 the demo window. No commit.
format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0, 'runs', '_dev', 'dash2'); C2 = fullfile(D2, 'code');
logf = fullfile(D2, 'progress.log'); lg = @(s) writelines(string(datetime('now')) + "  " + string(s), logf, 'WriteMode', 'append'); lg('i001 start');
runId = strtrim(fileread(fullfile(D2, 'mr003a_demo_run_id.txt')));
% ---- 1 wait for the mhb queue (pid 15560) to be idle with nothing queued
HB = fullfile(R0, 'runs', '_dev', 'mhb', 'mrq', 'heartbeat.txt'); QI = fullfile(R0, 'runs', '_dev', 'mhb', 'mrq', 'in'); t0 = tic; okWait = false;
while toc(t0) < 3 * 3600
    w = strtrim(fileread(HB)); q = dir(fullfile(QI, '*.m'));
    if (startsWith(w, 'idle') || startsWith(w, 'stopped')) && isempty(q), pause(3); w2 = strtrim(fileread(HB)); q = dir(fullfile(QI, '*.m')); if ~startsWith(w2, 'busy') && isempty(q), okWait = true; break, end, end
    if mod(round(toc(t0)), 300) < 10, writelines(sprintf('waiting for mhb queue: %s (%d queued), %.0f min', w, numel(q), toc(t0) / 60), fullfile(D2, 'i001_wait.txt')); end
    pause(10);
end
fprintf('1 mhb queue: %s after %.1f min (ok %d)\n', strtrim(fileread(HB)), toc(t0) / 60, okWait); lg(sprintf('i001 wait done ok %d', okWait));
if ~okWait, error('i001:wait', 'The mhb queue did not become idle within 3 h: nothing installed.'); end
% ---- 2 targets, guards, backup
F = {'app\MRSolve.m', 'MRSolve.m'; 'solveline\stageViews.m', 'stageViews.m'; 'app\pages\pageLap.m', 'pageLap.m'; 'app\pages\pageCar.m', 'pageCar.m'; ...
     'solveline\views\viewLapTraces.m', 'viewLapTraces.m'; 'solveline\views\viewDesignRecords.m', 'viewDesignRecords.m'; ...
     'solveline\stages\stageLapTraces.m', 'stageLapTraces.m'; 'solveline\stages\stageImportScoreMat.m', 'stageImportScoreMat.m'; ...
     'solveline\stages\stageDesignRecords.m', 'stageDesignRecords.m'; 'solveline\stages\stageFrameStructure.m', 'stageFrameStructure.m'; ...
     'solveline\importStages.m', 'importStages.m'; 'tests\app\test_page_lap_telemetry.m', 'test_page_lap_telemetry.m'; 'tests\app\test_page_car.m', 'test_page_car.m'; ...
     'tests\app\test_import_stages.m', 'test_import_stages.m'; 'tests\app\test_page_structure.m', 'test_page_structure.m'};
aM = 'IMPLEMENTED = {''Runs'', ''Corners'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Structure'', ''Robustness'', ''Export''}';
bM = 'IMPLEMENTED = {''Runs'', ''Car'', ''Corners'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Structure'', ''Robustness'', ''Export''}';
sM = fileread(fullfile(R0, 'app', 'MRSolve.m')); assert(strcmp(strrep(sM, aM, bM), fileread(fullfile(C2, 'MRSolve.m'))), 'i001: app\MRSolve.m changed since g001 built its shadow copy: nothing installed');
sV = fileread(fullfile(R0, 'solveline', 'stageViews.m')); nl = newline; if contains(sV, [char(13) newline]), nl = [char(13) newline]; end
aV = '    ''cadPackage'', {{@viewCadPackage, 1}});             % 20 Nov 2026: CAD package manifest and flag list (Export / CAD page)';
bV = ['    ''cadPackage'', {{@viewCadPackage, 1}}, ...          % 20 Nov 2026: CAD package manifest and flag list (Export / CAD page)' nl ...
      '    ''lapTraces'', {{@viewLapTraces, 1}}, ...            % 20 Nov 2026: the scorer''s laps with telemetry (Lap & events page, telemetry tab)' nl ...
      '    ''designRecords'', {{@viewDesignRecords, 1}});       % 20 Nov 2026: design notes and lists, word for word (Car page)'];
assert(strcmp(strrep(sV, aV, bV), fileread(fullfile(C2, 'stageViews.m'))), 'i001: solveline\stageViews.m changed since g001 built its shadow copy: nothing installed');
BK = fullfile(D2, ['backup_' char(datetime('now', 'Format', 'yyyyMMdd''T''HHmmss'))]); mkdir(BK); existed = false(size(F, 1), 1);
for k = 1:size(F, 1)
    t = fullfile(R0, F{k, 1}); existed(k) = isfile(t);
    if existed(k), b = fullfile(BK, F{k, 1}); if ~isfolder(fileparts(b)), mkdir(fileparts(b)); end, copyfile(t, b); end
end
writecell([F(:, 1), num2cell(existed)], fullfile(BK, 'manifest.csv'));
fprintf('2 backup %s: %d replaced files saved, %d new files (no backup needed)\n', BK, nnz(existed), nnz(~existed)); lg('i001 backup');
% ---- 3 install
for k = 1:size(F, 1), copyfile(fullfile(C2, F{k, 2}), fullfile(R0, F{k, 1}), 'f'); end
clear functions; rehash; lg('i001 installed');
w = cellfun(@(n) which(n), {'MRSolve', 'stageViews', 'pageLap', 'pageCar', 'importStages', 'stageFrameStructure', 'viewLapTraces'}, 'UniformOutput', false);
fprintf('3 which: %s\n', strjoin(w, ' | ')); assert(~any(contains(w, '_dev')), 'i001: a shadow file is on the path');
fprintf('3 IMPLEMENTED: %s | views: %s\n', strjoin(MRSolve.IMPLEMENTED, ' '), strjoin(stageViews(), ' '));
% ---- 4 tests and page checks, tracked code only
bad = {};
r = runtests(fullfile(R0, 'tests', 'app'));
fprintf('4 tests/app: passed %d failed %d incomplete %d of %d (%.0f s)\n', nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), numel(r), sum([r.Duration]));
for q = r([r.Failed]), bad{end + 1} = ['test ' q.Name]; fprintf('  FAILED %s\n', q.Name); try, d = q.Details.DiagnosticRecord; for j = 1:numel(d), x = d(j).Report; fprintf('%s\n', x(1:min(end, 1200))); end, catch, end, end %#ok<SAGROW>
for q = r([r.Incomplete]), fprintf('  incomplete %s\n', q.Name); end
G = struct('Runs', [0 3], 'Car', [0 3], 'Corners', [3 9], 'Mass', [1 5], 'Aero', [4 1], 'IntakeExhaust', [3 1], 'Lap', [6 2], 'Structure', [6 10], 'Robustness', [0 0], 'Export', [1 6]);   % g001 (shadow) results
try
    app1 = MRSolve(RunStore(), runId, '', struct('visible', false)); fprintf('4 banner: %s\n', app1.bannerText());
    for key = MRSolve.IMPLEMENTED
        app1.show(key{1}); drawnow; P1 = app1.pages.(key{1}); pp = P1.panel; nt = ''; if isfield(P1.ui, 'note'), nt = P1.ui.note.Text; end
        axs = findall(pp, 'Type', 'axes'); nAx = 0; for a = 1:numel(axs), nAx = nAx + ~isempty(axs(a).Children); end
        tbs = findall(pp, 'Type', 'uitable'); nTb = 0; for a = 1:numel(tbs), nTb = nTb + ~isempty(tbs(a).Data); end
        same = isequal([nAx nTb], G.(key{1})) && isempty(app1.statusText());
        fprintf('4 %-14s status "%s" | axes with content %d of %d | tables with rows %d of %d | as in g001 %d | note "%s"\n', key{1}, app1.statusText(), nAx, numel(axs), nTb, numel(tbs), same, nt);
        if ~same, bad{end + 1} = ['page ' key{1}]; end %#ok<SAGROW>
    end
    U = app1.pages.Lap.ui; fprintf('4 Lap telemetry: "%s" | laps %d | map %d speed %d gear %d gg %d\n', U.telNote.Text, numel(U.lap.Items), numel(U.axMap.Children), numel(U.axSpeed.Children), numel(U.axGear.Children), numel(U.axGG.Children));
    delete(app1);
catch e, bad{end + 1} = ['pages: ' e.message]; disp(getReport(e, 'extended', 'hyperlinks', 'off')); try, delete(app1); catch, end, end
% ---- 5 failure: restore
if ~isempty(bad)
    fprintf('5 FAILURES: %s -> restoring\n', strjoin(bad, ' | ')); PK = fullfile(BK, '_new_files_parked'); mkdir(PK);
    for k = 1:size(F, 1)
        t = fullfile(R0, F{k, 1});
        if existed(k), copyfile(fullfile(BK, F{k, 1}), t, 'f'); else, movefile(t, fullfile(PK, F{k, 2})); end
    end
    clear functions; rehash; [~, tx] = system('git diff --stat'); fprintf('5 restored; git diff --stat now:\n%s\n', tx); lg('i001 RESTORED');
else
    fprintf('5 all checks pass on the tracked code\n');
    cmd = sprintf('start "MRSolve demo MR003A (tracked)" matlab -nosplash -r "cd(''%s''); setup; app = MRSolve([], ''%s'');"', R0, runId);
    [st, tx] = system(cmd); fprintf('6 launch status %d %s\n6 command: %s\n', st, tx, cmd); writelines(string(cmd), fullfile(D2, 'mr003a_demo_launch_tracked.txt'));
end
[~, tx] = system('git diff --numstat'); fprintf('git diff --numstat (tracked):\n%s\n', tx);
for k = 1:size(F, 1), if ~existed(k), t = fullfile(R0, F{k, 1}); if isfile(t), fprintf('new %5d lines  %s\n', numel(readlines(t)), F{k, 1}); end, end, end
for k = 1:size(F, 1), if existed(k), t = fullfile(R0, F{k, 1}); fprintf('replaced %5d -> %5d lines  %s\n', numel(readlines(fullfile(BK, F{k, 1}))), numel(readlines(t)), F{k, 1}); end, end
[~, tx] = system('git status --short -- app solveline tests'); disp(tx); lg('i001 end');
