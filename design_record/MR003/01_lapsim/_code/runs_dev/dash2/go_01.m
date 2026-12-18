% go_01.m (20 Nov 2026, adjusted for the lead's go) - demo build in the dash2 queue instance (copy to mrq\in\g001.m).
% NOTHING is installed into the repo: the new and patched files live in runs\_dev\dash2\code\ (C2), which is put FIRST on
% the path here and in the lead's dashboard window, so the shadow pages, stages, views, stageViews and the shadow MRSolve
% class (with 'Car' in IMPLEMENTED) take precedence over the tracked ones.
% A traces (own job, three cars, checked)  B shadow MRSolve / stageViews + tests of the new code  D intake / exhaust rev H
% E the MR003A 'import2' run  F tests\app (with C2 first)  G every page hidden, component tree only  H the lead's window.
% Writes only under runs\ (run record, stage cache, dash2). No commit, no delete, no tracked-file change.
format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0, 'runs', '_dev', 'dash2'); C2 = fullfile(D2, 'code'); LD = fullfile(D2, 'lap'); SN = fullfile(D2, 'snapshots');
logf = fullfile(D2, 'progress.log'); lg = @(s) writelines(string(datetime('now')) + "  " + string(s), logf, 'WriteMode', 'append'); lg('g001 start');
GO = struct('ok', true, 'msg', {{}});
% ---------------------------------------------------------------------------------------------- A traces
TF = fullfile(LD, 'MR003A_traces_dash.mat');
needJob = ~isfile(TF); if ~needJob, z_ = load(TF, 'cars'); needJob = ~any(strcmp({z_.cars.name}, 'RB_r6p3b')); end
if needJob
    lg('g001 A trace job'); try, eval(fileread(fullfile(LD, 'job_lap_traces.m'))); catch e, GO.ok = false; GO.msg{end + 1} = ['A: ' e.message]; disp(getReport(e, 'extended', 'hyperlinks', 'off')); end
    cd(R0);
end
if GO.ok
    Z = load(TF, 'cars', 'meta'); aL = {sprintf('A frame basis: %s', Z.meta.frame)};
    for q = 1:numel(Z.cars), S_ = Z.cars(q).S; aL{end + 1} = sprintf('A %s: capped %.3f | uncapped %.3f | FSG stretch %.3f | times %s | per event capped %s uncapped %s | bars %s | %d laps', Z.cars(q).name, S_.pointsCapped.total, S_.pointsUncapped.total, S_.stretch.pointsCapped.total, mat2str(round(S_.times(:)', 3)), mat2str(round(S_.pointsCapped.perEvent, 2)), mat2str(round(S_.pointsUncapped.perEvent, 2)), mat2str(round(S_.bars)), numel(Z.cars(q).events)); end %#ok<SAGROW>
    fprintf('%s\n', aL{:}); writelines(string(aL(:)), fullfile(D2, 'g001_A_totals.txt'));
end
lg('g001 A end');
% ---------------------------------------------------------------------------------------------- B shadow MRSolve / stageViews, tests
pM = fullfile(R0, 'app', 'MRSolve.m'); sM = fileread(pM);
aM = 'IMPLEMENTED = {''Runs'', ''Corners'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Structure'', ''Robustness'', ''Export''}';
bM = 'IMPLEMENTED = {''Runs'', ''Car'', ''Corners'', ''Mass'', ''Aero'', ''IntakeExhaust'', ''Lap'', ''Structure'', ''Robustness'', ''Export''}';
pV = fullfile(R0, 'solveline', 'stageViews.m'); sV = fileread(pV); nl = newline; if contains(sV, [char(13) newline]), nl = [char(13) newline]; end
aV = '    ''cadPackage'', {{@viewCadPackage, 1}});             % 20 Nov 2026: CAD package manifest and flag list (Export / CAD page)';
bV = ['    ''cadPackage'', {{@viewCadPackage, 1}}, ...          % 20 Nov 2026: CAD package manifest and flag list (Export / CAD page)' nl ...
      '    ''lapTraces'', {{@viewLapTraces, 1}}, ...            % 20 Nov 2026: the scorer''s laps with telemetry (Lap & events page, telemetry tab)' nl ...
      '    ''designRecords'', {{@viewDesignRecords, 1}});       % 20 Nov 2026: design notes and lists, word for word (Car page)'];
if GO.ok && (count(sM, aM) ~= 1 || count(sV, aV) ~= 1), GO.ok = false; GO.msg{end + 1} = sprintf('B: patch context not found (MRSolve %d, stageViews %d)', count(sM, aM), count(sV, aV)); end
if GO.ok
    pk = fullfile(C2, '_parked'); if ~isfolder(pk), mkdir(pk); end
    for f = {'MRSolve.m', 'stageViews.m', 'solvelineStages.m'}      % the old shadow copies of 19-20 Nov (w001) leave the path folder
        if isfile(fullfile(C2, f{1})), movefile(fullfile(C2, f{1}), fullfile(pk, [f{1} '.w001'])); end
    end
    fid = fopen(fullfile(C2, 'MRSolve.m'), 'w'); fwrite(fid, strrep(sM, aM, bM)); fclose(fid);
    fid = fopen(fullfile(C2, 'stageViews.m'), 'w'); fwrite(fid, strrep(sV, aV, bV)); fclose(fid);
    addpath(C2, '-begin'); clear MRSolve stageViews importStages pageLap pageCar stageFrameStructure; rehash;
    fprintf('B which: MRSolve %s | stageViews %s | pageLap %s | stageFrameStructure %s | importStages %s\n', which('MRSolve'), which('stageViews'), which('pageLap'), which('stageFrameStructure'), which('importStages'));
    fprintf('B IMPLEMENTED: %s | views: %s\n', strjoin(MRSolve.IMPLEMENTED, ' '), strjoin(stageViews(), ' '));
    % rule V on the shadow pages / views (test_viz_readonly scans only the repo folders)
    io = '(?<![\w.])(load|readtable|save|writetable|fopen|fileread|readlines|readmatrix|dir)\s*\(';
    for f = {'pageLap', 'pageCar', 'viewLapTraces', 'viewDesignRecords'}
        t = regexprep(fileread(fullfile(C2, [f{1} '.m'])), '%[^\n]*', ''); h = [regexp(t, io, 'tokens'), regexp(t, '(?<![\w.])(fsScoreCar|lap_sim|fsLapTraces|stage[A-Z]\w*|runSolveline|bfe\w*)\s*\(', 'tokens')];
        fprintf('B rule V %-18s file / solver calls: %d\n', f{1}, numel(h)); if ~isempty(h), GO.ok = false; GO.msg{end + 1} = ['B: rule V ' f{1}]; end
    end
    lg('g001 B tests');
    for t = {'test_import_stages', 'test_page_lap_telemetry', 'test_page_car', 'test_page_structure', 'test_page_corners', 'test_page_export'}
        r = runtests(fullfile(C2, [t{1} '.m'])); fprintf('B %s: passed %d failed %d incomplete %d\n', t{1}, nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]));
        for q = r(~[r.Passed]), GO.ok = false; GO.msg{end + 1} = ['B: ' q.Name]; try, d = q.Details.DiagnosticRecord; for j = 1:numel(d), x = d(j).Report; fprintf('%s\n', x(1:min(end, 1500))); end, catch, end, end
    end
end
% ---------------------------------------------------------------------------------------------- D intake / exhaust rev H inputs
if GO.ok
    try
        T = readtable('C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_demo_records\MR003_ie_capsules_revH.csv', 'TextType', 'char', 'Delimiter', ',');
        [un, ~, j] = unique(T.name, 'stable'); ie = struct('name', {}, 'kind', {}, 'P', {}, 'r', {}, 'clr', {}, 'rides', {}, 'status', {}, 'clrHeat', {}, 'clrFuel', {});
        for k = 1:numel(un)
            R_ = T(j == k, :); [~, o] = sort(R_.i); R_ = R_(o, :);
            ie(k) = struct('name', un{k}, 'kind', R_.kind{1}, 'P', [R_.x R_.y R_.z], 'r', R_.r_mm(1), 'clr', R_.clr_frame_mm(1), 'rides', R_.rides{1}, ...
                'status', R_.status{1}, 'clrHeat', R_.clr_heat_shielded_mm(1), 'clrFuel', R_.clr_fuel_mm(1));
        end
        Lr = load(fullfile(R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')); ko5 = struct('ie', ie, 'cloud', Lr.r62.I.cloud); I5 = struct('S', Lr.r62.I.S);
        src = 'ko5.ie = MR003_ie_capsules_revH.csv (rows grouped by name, ordered by i); ko5.cloud, I5.S = runs/_dev/frame2/r6p2_final.mat (r62.I); assembled 20 Nov 2026'; %#ok<NASGU>
        IEH = fullfile(D2, 'mr003a_ie_revH_inputs.mat'); save(IEH, 'ko5', 'I5', 'src'); fprintf('D rev H: %d capsules\n', numel(ie));
    catch e, GO.ok = false; GO.msg{end + 1} = ['D: ' e.message]; disp(getReport(e, 'extended', 'hyperlinks', 'off')); end
end
% ---------------------------------------------------------------------------------------------- E the run
runD = [];
if GO.ok
    lg('g001 E run');
    SK3 = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\MR003_frame_r6p3b_skeleton.csv';
    F3 = fullfile(R0, 'runs', '_dev', 'frame2', 'r6p3b_final.mat'); T3 = fullfile(R0, 'runs', '_dev', 'cadpack', 'tabs_r6p3b');
    if isfile(F3)
        fso = struct('frameFile', F3, 'skeletonFile', SK3, 'membersFile', '', 'tabsFile', fullfile(T3, 'tabs.csv'), 'pickupLoadsFile', '', ...
            'tabsDocFile', fullfile(T3, 'tabs.md'), 'scoreFile', '', 'consoleFile', '');
    else
        fso = struct(); GO.msg{end + 1} = 'E: runs/_dev/frame2/r6p3b_final.mat NOT found: Structure page shows the r6.2 record (its own label)';
    end
    so = struct('layoutMass', struct('layoutRun', '20261116T223158_9ca398'), 'score', struct('tracesFile', TF, 'car', 'RB_r6p3b'), 'lapTraces', struct('tracesFile', TF, 'car', 'RB_r6p3b'), ...
        'frameStructure', fso, 'aeroPackage', struct('skeletonFile', SK3), 'intakeExhaust', struct('skeletonFile', SK3, 'clearFile', '', 'ieFile', IEH), 'cornersPack', struct('skeletonFile', SK3), ...
        'cadPackage', struct('packageDir', 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_CAD_package'));
    for attempt = 1:2
        try
            runD = runSolveline(struct('id', 'MR003A'), 'import2', struct('registry', 'importStages', 'stageOpts', so, 'quiet', true));
            fprintf('E attempt %d: RUN %s status %s\n', attempt, runD.runId, runD.status);
            for k = 1:numel(runD.stages), s = runD.stages(k); fprintf('  %-14s %-10s | %s\n', s.name, s.status, s.gate.message); for w = 1:numel(s.warnings), fprintf('       warning: %s\n', s.warnings{w}); end, end
            badS = {runD.stages(~ismember({runD.stages.status}, {'done', 'cached'})).name};
        catch e, disp(getReport(e, 'extended', 'hyperlinks', 'off')); badS = {'(error)'}; runD = []; end
        if isempty(badS), break, end
        fprintf('E: not done: %s -> r6.2 skeleton defaults for aero / intake-exhaust / corners\n', strjoin(badS, ', '));
        SK2 = fullfile(R0, 'runs', '_dev', 'cadpack', 'frame', 'MR003_frame_r6p2_skeleton.csv');
        so.aeroPackage.skeletonFile = SK2; so.intakeExhaust.skeletonFile = SK2; so.cornersPack = struct();
        if any(strcmp(badS, 'frameStructure')), fprintf('E: frameStructure did NOT take the r6.3b record: left as is\n'); GO.msg{end + 1} = 'E: frameStructure r6.3b failed'; end
    end
    if isempty(runD) || ~strcmp(runD.status, 'done'), GO.ok = false; GO.msg{end + 1} = 'E: the import2 run is not done'; else, writelines(runD.runId, fullfile(D2, 'mr003a_demo_run_id.txt')); end
end
% ---------------------------------------------------------------------------------------------- F tests (C2 first)
if ~isempty(runD)
    lg('g001 F tests'); suite = matlab.unittest.TestSuite.fromFolder(fullfile(R0, 'tests', 'app'));
    shad = {'test_import_stages', 'test_page_structure', 'test_page_corners', 'test_page_export'};   % superseded by the shadow copies run in B
    keep = ~startsWith({suite.Name}, strcat(shad, '/')); r = run(suite(keep));
    fprintf('F tests/app (C2 first; %d tests of the 4 superseded files left to B): passed %d failed %d incomplete %d of %d (%.0f s)\n', nnz(~keep), nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), numel(r), sum([r.Duration]));
    for q = r([r.Failed]), GO.msg{end + 1} = ['F: ' q.Name]; fprintf('  FAILED %s\n', q.Name); end
    for q = r([r.Incomplete]), fprintf('  incomplete %s\n', q.Name); end
end
% ---------------------------------------------------------------------------------------------- G pages, hidden
if ~isempty(runD)
    lg('g001 G pages');
    try
        app1 = MRSolve(RunStore(), runD.runId, '', struct('visible', false)); fprintf('G banner: %s\n', app1.bannerText());
        for key = MRSolve.IMPLEMENTED
            app1.show(key{1}); drawnow; P1 = app1.pages.(key{1}); pp = P1.panel; nt = ''; if isfield(P1.ui, 'note'), nt = P1.ui.note.Text; end
            axs = findall(pp, 'Type', 'axes'); nAx = 0; for a = 1:numel(axs), nAx = nAx + ~isempty(axs(a).Children); end
            tbs = findall(pp, 'Type', 'uitable'); nTb = 0; for a = 1:numel(tbs), nTb = nTb + ~isempty(tbs(a).Data); end
            fprintf('G %-14s status "%s" | axes with content %d of %d | tables with rows %d of %d | note "%s"\n', key{1}, app1.statusText(), nAx, numel(axs), nTb, numel(tbs), nt);
        end
        U = app1.pages.Lap.ui; fprintf('G Lap telemetry: "%s" | laps %d | map %d speed %d gear %d gg %d children\n', U.telNote.Text, numel(U.lap.Items), numel(U.axMap.Children), numel(U.axSpeed.Children), numel(U.axGear.Children), numel(U.axGG.Children));
        disp(U.table.Data); disp(app1.pages.Car.ui.list.Data(:, [1 2 6 7]));
        delete(app1);
    catch e, disp(getReport(e, 'extended', 'hyperlinks', 'off')); try, delete(app1); catch, end, GO.msg{end + 1} = ['G: ' e.message]; end
end
% ---------------------------------------------------------------------------------------------- H the lead's window
if ~isempty(runD) && strcmp(runD.status, 'done')
    cmd = sprintf('start "MRSolve demo MR003A" matlab -nosplash -r "cd(''%s''); setup; addpath(''%s'', ''-begin''); app = MRSolve([], ''%s'');"', R0, C2, runD.runId);
    [st_, tx_] = system(cmd); fprintf('H launch status %d %s\nH command: %s\n', st_, tx_, cmd); writelines(string(cmd), fullfile(D2, 'mr003a_demo_launch.txt'));
end
[~, tx_] = system('git status --short -- app solveline tests'); disp(tx_); [~, tx_] = system('git diff --stat'); disp(tx_);
fprintf('GO ok %d | %s\n', GO.ok, strjoin(GO.msg, ' | ')); lg('g001 end');
mrqStop = true;
