% PRIORITY: one run record for the MR003A car that the implemented pages can read (import solveline; nothing is solved)
format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2'); addpath(fullfile(D2,'code')); rehash;
logf = fullfile(D2, 'progress.log'); lg = @(s) writelines(string(datetime('now')) + "  " + string(s), logf, 'WriteMode', 'append');
lockf = fullfile(D2, 'u002.lock');
if isfile(lockf)
    disp('u002 already taken by the other queue instance');
else
    writelines(sprintf('pid %d', feature('getpid')), lockf); lg(sprintf('u002 start pid %d', feature('getpid')));
    SK = fullfile(R0,'runs','_dev','cadpack','frame','MR003_frame_r6p2_skeleton.csv');
    so = struct('layoutMass', struct('layoutRun', '20261116T223158_9ca398'), 'aeroPackage', struct('skeletonFile', SK), ...
        'intakeExhaust', struct('skeletonFile', SK, 'clearFile', ''));
    o = struct('registry', 'importStages', 'stages', {{'layoutMass', 'score', 'aeroPackage', 'intakeExhaust'}}, 'stageOpts', so);
    runI = [];
    try
        runI = runSolveline(struct('id', 'MR003A'), 'import', o);
        fprintf('RUN %s status %s\n', runI.runId, runI.status);
        for k = 1:numel(runI.stages), s = runI.stages(k); if s.selected, fprintf('  %-14s %-10s %.1f s | %s\n', s.name, s.status, s.wall_s, s.gate.message); for w = 1:numel(s.warnings), fprintf('       warning: %s\n', s.warnings{w}); end, end, end
        writelines(runI.runId, fullfile(D2, 'mr003a_run_id.txt'));
    catch e
        disp(getReport(e, 'extended', 'hyperlinks', 'off'));
    end
    lg('u002 run made');
    try
        Lr = load(fullfile(R0,'runs','_dev','frame2','r6p2_final.mat')); fprintf('frame record names its layout source: %s\n', Lr.r62.I.src.layout);
        Rl = runRecordRead(fullfile(R0, 'runs', '20261116T223158_9ca398', 'run.json')); kl = find(strcmp({Rl.stages.name}, 'layoutMass'), 1); fprintf('layout run 20261116T223158_9ca398 output: %s\n', Rl.stages(kl).outputsPath);
    catch e, disp(e.message); end
    try
        q1 = load(fullfile(R0,'runs','_dev','frame2','r6_inputs.mat'), 'ko5'); q2 = load(fullfile(R0,'runs','_dev','cadpack','ie_aero','ie_revG.mat'));
        a = q1.ko5.ie; b = q2.ie; same = numel(a) == numel(b); dmax = 0; for k = 1:min(numel(a), numel(b)), if ~strcmp(a(k).name, b(k).name) || ~isequal(size(a(k).P), size(b(k).P)), same = false; fprintf('  differs: %s | %s\n', a(k).name, b(k).name); else, dmax = max(dmax, max(abs(double(a(k).P(:)) - double(b(k).P(:))))); end, end
        fprintf('r6_inputs ko5.ie against ie_revG.mat: same names / sizes %d, largest point difference %.4g mm\n', same, dmax);
    catch e, disp(e.message); end
    % every implemented page on the new run, hidden: status, note, component tree (no pixels)
    if ~isempty(runI)
        try
            S1 = RunStore(); app1 = MRSolve(S1, runI.runId, '', struct('visible', false)); fprintf('banner: %s\n', app1.bannerText());
            for key = MRSolve.IMPLEMENTED
                tic; app1.show(key{1}); drawnow; P1 = app1.pages.(key{1}); nt = ''; if isfield(P1.ui, 'note'), nt = P1.ui.note.Text; end
                pp = P1.panel; axs = findall(pp, 'Type', 'axes'); nAxFull = 0; for a = 1:numel(axs), nAxFull = nAxFull + ~isempty(axs(a).Children); end
                tbs = findall(pp, 'Type', 'uitable'); nTbFull = 0; for a = 1:numel(tbs), nTbFull = nTbFull + ~isempty(tbs(a).Data); end
                fprintf('%-14s %.1f s | status "%s" | axes with content %d of %d | tables with rows %d of %d | note "%s"\n', key{1}, toc, app1.statusText(), nAxFull, numel(axs), nTbFull, numel(tbs), nt);
                lg(['new run shown ' key{1}]);
            end
            disp(app1.pages.Lap.ui.table.Data);
            M1 = app1.pages.Mass.ui; fprintf('Mass: stations %d x %d, rules %d rows\n', size(M1.stations.Data), height(M1.rules.Data)); disp(M1.mass.Data); disp(M1.frame.Data);
            I1 = app1.pages.IntakeExhaust.ui; disp(I1.table.Data(:, 1:5));
            Tr = app1.pages.Runs.ui.runs.Data; fprintf('Runs: %d rows; first row %s %s %s %s capped %.2f uncapped %.2f\n', height(Tr), Tr.runId{1}, Tr.specId{1}, Tr.solveline{1}, Tr.status{1}, Tr.pointsCapped(1), Tr.pointsUncapped(1));
            delete(app1);
        catch e
            disp(getReport(e, 'extended', 'hyperlinks', 'off')); try, delete(app1); catch, end
        end
    end
    lg('u002 end');
end
