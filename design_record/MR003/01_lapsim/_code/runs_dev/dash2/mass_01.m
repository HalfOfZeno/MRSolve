% mass_01.m (20 Nov 2026): the Mass & layout page shows the final MR003A car (user request "Fix the mass page from the
% dashboard", relayed by the coordinator). Shadow tests first; back up every replaced file; install; a new import2 run
% (its other stages come from the cache); tests\app and every page on the TRACKED code; restore on any failure. No commit.
% Files: app\pages\pageMass.m, solveline\views\viewLayoutMass.m, solveline\importStages.m, tests\app\test_page_mass.m,
% tests\app\test_import_stages.m (replaced); solveline\stages\stageImportCarMass.m (new). None is loaded by the mhb
% pullrod jobs (runSolveline 'derive' with stages {'corners'}: runSolveline builds views and options only for the
% SELECTED stages, solvelineStages registry); checked below against the queued mhb job files before installing.
format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0, 'runs', '_dev', 'dash2'); C2 = fullfile(D2, 'code');
logf = fullfile(D2, 'progress.log'); lg = @(s) writelines(string(datetime('now')) + "  " + string(s), logf, 'WriteMode', 'append'); lg('m001 start');
OK = true; msg = {};
% ---- 0 the mhb jobs must not select layoutMass or use the import registry
MQ = fullfile(R0, 'runs', '_dev', 'mhb', 'mrq'); jf = [dir(fullfile(MQ, 'in', '*.m')); dir(fullfile(MQ, 'held', '*.m')); dir(fullfile(R0, 'runs', '_dev', 'pullrod', '*.m'))];
hit = {}; for k = 1:numel(jf), t = fileread(fullfile(jf(k).folder, jf(k).name)); if contains(t, {'layoutMass', 'importStages', 'pageMass', 'viewLayoutMass'}), hit{end + 1} = jf(k).name; end, end %#ok<SAGROW>
fprintf('0 mhb heartbeat: %s | job / script files checked %d | naming a file of this install: %s\n', strtrim(fileread(fullfile(MQ, 'heartbeat.txt'))), numel(jf), strjoin(hit, ', '));
if ~isempty(hit)
    t0 = tic; while toc(t0) < 3 * 3600, w = strtrim(fileread(fullfile(MQ, 'heartbeat.txt'))); if ~startsWith(w, 'busy') && isempty(dir(fullfile(MQ, 'in', '*.m'))), break, end, pause(10); end
    fprintf('0 waited %.1f min for the mhb queue: %s\n', toc(t0) / 60, strtrim(fileread(fullfile(MQ, 'heartbeat.txt'))));
end
% ---- 1 shadow tests
F = {'app\pages\pageMass.m', 'pageMass.m'; 'solveline\views\viewLayoutMass.m', 'viewLayoutMass.m'; 'solveline\importStages.m', 'importStages.m'; ...
     'solveline\stages\stageImportCarMass.m', 'stageImportCarMass.m'; 'tests\app\test_page_mass.m', 'test_page_mass.m'; 'tests\app\test_import_stages.m', 'test_import_stages.m'};
addpath(C2, '-begin'); clear pageMass viewLayoutMass importStages stageImportCarMass; rehash;
for t = {'test_page_mass', 'test_import_stages'}
    r = runtests(fullfile(C2, [t{1} '.m'])); fprintf('1 shadow %s: passed %d failed %d incomplete %d\n', t{1}, nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]));
    for q = r(~[r.Passed]), OK = false; msg{end + 1} = ['shadow ' q.Name]; try, d = q.Details.DiagnosticRecord; for j = 1:numel(d), x = d(j).Report; fprintf('%s\n', x(1:min(end, 1500))); end, catch, end, end %#ok<SAGROW>
end
for f = {'pageMass', 'viewLayoutMass'}
    t = regexprep(fileread(fullfile(C2, [f{1} '.m'])), '%[^\n]*', ''); h = regexp(t, '(?<![\w.])(load|readtable|save|writetable|fopen|fileread|massProperties|stage[A-Z]\w*)\s*\(', 'tokens');
    fprintf('1 rule V %s: %d file / solver calls\n', f{1}, numel(h)); if ~isempty(h), OK = false; msg{end + 1} = ['rule V ' f{1}]; end %#ok<SAGROW>
end
rmpath(C2); clear pageMass viewLayoutMass importStages stageImportCarMass; rehash; lg(sprintf('m001 shadow ok %d', OK));
% ---- 2 backup + install
if OK
    BK = fullfile(D2, ['backup_' char(datetime('now', 'Format', 'yyyyMMdd''T''HHmmss'))]); mkdir(BK); existed = false(size(F, 1), 1);
    for k = 1:size(F, 1), t = fullfile(R0, F{k, 1}); existed(k) = isfile(t); if existed(k), b = fullfile(BK, F{k, 1}); if ~isfolder(fileparts(b)), mkdir(fileparts(b)); end, copyfile(t, b); end, end
    writecell([F(:, 1), num2cell(existed)], fullfile(BK, 'manifest.csv'));
    for k = 1:size(F, 1), copyfile(fullfile(C2, F{k, 2}), fullfile(R0, F{k, 1}), 'f'); end
    clear functions; rehash; fprintf('2 backup %s (%d files); installed %d files; which pageMass %s | viewLayoutMass %s | stageImportCarMass %s\n', BK, nnz(existed), size(F, 1), which('pageMass'), which('viewLayoutMass'), which('stageImportCarMass'));
    lg('m001 installed');
end
% ---- 3 the new import2 run (same options as g001; unchanged stages come from the cache)
runM = [];
if OK
    TF = fullfile(D2, 'lap', 'MR003A_traces_dash.mat'); IEH = fullfile(D2, 'mr003a_ie_revH_inputs.mat');
    SK3 = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\MR003_frame_r6p3b_skeleton.csv';
    F3 = fullfile(R0, 'runs', '_dev', 'frame2', 'r6p3b_final.mat'); T3 = fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs_r6p3b');
    fso = struct('frameFile', F3, 'skeletonFile', SK3, 'membersFile', '', 'tabsFile', fullfile(T3, 'tabs.csv'), 'pickupLoadsFile', '', 'tabsDocFile', fullfile(T3, 'tabs.md'), 'scoreFile', '', 'consoleFile', '');
    so = struct('layoutMass', struct(), 'score', struct('tracesFile', TF, 'car', 'RB_r6p3b'), 'lapTraces', struct('tracesFile', TF, 'car', 'RB_r6p3b'), 'frameStructure', fso, ...
        'aeroPackage', struct('skeletonFile', SK3), 'intakeExhaust', struct('skeletonFile', SK3, 'clearFile', '', 'ieFile', IEH), 'cornersPack', struct('skeletonFile', SK3), ...
        'cadPackage', struct('packageDir', 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_CAD_package'));
    try
        runM = runSolveline(struct('id', 'MR003A'), 'import2', struct('registry', 'importStages', 'stageOpts', so, 'quiet', true));
        fprintf('3 RUN %s status %s\n', runM.runId, runM.status);
        for k = 1:numel(runM.stages), s = runM.stages(k); fprintf('  %-14s %-10s | %s\n', s.name, s.status, s.gate.message); for w = 1:numel(s.warnings), fprintf('       warning: %s\n', s.warnings{w}); end, end
        if ~strcmp(runM.status, 'done'), OK = false; msg{end + 1} = 'run not done'; else, writelines(runM.runId, fullfile(D2, 'mr003a_demo_run_id.txt')); end
    catch e, OK = false; msg{end + 1} = ['run: ' e.message]; disp(getReport(e, 'extended', 'hyperlinks', 'off')); end
    lg('m001 run');
end
% ---- 4 tests\app and pages on the tracked code
if OK
    r = runtests(fullfile(R0, 'tests', 'app'));
    fprintf('4 tests/app: passed %d failed %d incomplete %d of %d (%.0f s)\n', nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), numel(r), sum([r.Duration]));
    for q = r([r.Failed]), OK = false; msg{end + 1} = ['test ' q.Name]; fprintf('  FAILED %s\n', q.Name); end %#ok<SAGROW>
    for q = r([r.Incomplete]), fprintf('  incomplete %s\n', q.Name); end
    try
        app1 = MRSolve(RunStore(), runM.runId, '', struct('visible', false)); fprintf('4 banner: %s\n', app1.bannerText());
        for key = MRSolve.IMPLEMENTED
            app1.show(key{1}); drawnow; P1 = app1.pages.(key{1}); pp = P1.panel; nt = ''; if isfield(P1.ui, 'note'), nt = P1.ui.note.Text; end
            axs = findall(pp, 'Type', 'axes'); nAx = 0; for a = 1:numel(axs), nAx = nAx + ~isempty(axs(a).Children); end
            tbs = findall(pp, 'Type', 'uitable'); nTb = 0; for a = 1:numel(tbs), nTb = nTb + ~isempty(tbs(a).Data); end
            fprintf('4 %-14s status "%s" | axes with content %d of %d | tables with rows %d of %d | note "%s"\n', key{1}, app1.statusText(), nAx, numel(axs), nTb, numel(tbs), nt);
            if ~isempty(app1.statusText()), OK = false; msg{end + 1} = ['page ' key{1}]; end %#ok<SAGROW>
        end
        U = app1.pages.Mass.ui; disp(U.carSummary.Data); disp(U.massCheck.Data); fprintf('%s\n', U.gaps.Value{:}); disp(U.cadParts.Data); disp(U.mass.Data);
        if ~contains(app1.pages.Mass.ui.note.Text, 'car record (import)'), OK = false; msg{end + 1} = 'Mass page does not show the car record'; end
        delete(app1);
    catch e, OK = false; msg{end + 1} = ['pages: ' e.message]; disp(getReport(e, 'extended', 'hyperlinks', 'off')); try, delete(app1); catch, end, end
end
% ---- 5 restore on failure, else the demo window (tracked path)
if exist('BK', 'var') && ~OK
    PK = fullfile(BK, '_new_files_parked'); mkdir(PK);
    for k = 1:size(F, 1), t = fullfile(R0, F{k, 1}); if existed(k), copyfile(fullfile(BK, F{k, 1}), t, 'f'); elseif isfile(t), movefile(t, fullfile(PK, F{k, 2})); end, end
    clear functions; rehash; fprintf('5 FAILED (%s): backups restored, new files parked in %s\n', strjoin(msg, ' | '), PK); lg('m001 RESTORED');
elseif OK
    cmd = sprintf('start "MRSolve demo MR003A (mass)" matlab -nosplash -r "cd(''%s''); setup; app = MRSolve([], ''%s''); app.show(''Mass'');"', R0, runM.runId);
    [st, tx] = system(cmd); fprintf('5 all checks pass | launch status %d %s\n5 command: %s\n', st, tx, cmd);
else
    fprintf('5 nothing installed: %s\n', strjoin(msg, ' | '));
end
if exist('BK', 'var'), for k = 1:size(F, 1), t = fullfile(R0, F{k, 1}); if isfile(t), if existed(k), fprintf('replaced %4d -> %4d lines  %s\n', numel(readlines(fullfile(BK, F{k, 1}))), numel(readlines(t)), F{k, 1}); else, fprintf('new      %4d lines  %s\n', numel(readlines(t)), F{k, 1}); end, end, end, end
[~, tx] = system('git diff --numstat'); fprintf('git diff --numstat:\n%s\n', tx); lg('m001 end');
