format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2'); C2 = fullfile(D2,'code'); addpath(C2);
PK = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_CAD_package';
d = dir(fullfile(PK, '*')); disp({d.name});
IEF = fullfile(D2, 'mr003a_ie_revG_inputs.mat'); SK = fullfile(R0,'runs','_dev','cadpack','frame','MR003_frame_r6p2_skeleton.csv');
so = struct('layoutMass', struct('layoutRun', '20261116T223158_9ca398'), 'aeroPackage', struct('skeletonFile', SK), ...
    'intakeExhaust', struct('skeletonFile', SK, 'clearFile', '', 'ieFile', IEF), 'cadPackage', struct('packageDir', PK));
runK = [];
try
    runK = runSolveline(struct('id', 'MR003A'), 'import', struct('registry', 'importStages', 'stageOpts', so, 'quiet', true));
    fprintf('RUN %s status %s\n', runK.runId, runK.status); writelines(runK.runId, fullfile(D2, 'mr003a_run_id_full.txt'));
    for k = 1:numel(runK.stages), s = runK.stages(k); fprintf('  %-14s %-10s | %s\n', s.name, s.status, s.gate.message); for w = 1:numel(s.warnings), fprintf('       warning: %s\n', s.warnings{w}); end, end
catch e, disp(getReport(e, 'extended', 'hyperlinks', 'off')); end
if ~isempty(runK)
    try
        fprintf('which MRSolve: %s\n', which('MRSolve'));
        app1 = MRSolve(RunStore(), runK.runId, '', struct('visible', false)); fprintf('banner: %s\n', app1.bannerText());
        for key = MRSolve.IMPLEMENTED
            tic; app1.show(key{1}); drawnow; P1 = app1.pages.(key{1}); nt = ''; if isfield(P1.ui, 'note'), nt = P1.ui.note.Text; end
            pp = P1.panel; axs = findall(pp, 'Type', 'axes'); nAx = 0; for a = 1:numel(axs), nAx = nAx + ~isempty(axs(a).Children); end
            tbs = findall(pp, 'Type', 'uitable'); nTb = 0; for a = 1:numel(tbs), nTb = nTb + ~isempty(tbs(a).Data); end
            fprintf('%-14s %.1f s | status "%s" | axes with content %d of %d | tables with rows %d of %d | note "%s"\n', key{1}, toc, app1.statusText(), nAx, numel(axs), nTb, numel(tbs), nt);
        end
        U = app1.pages.Structure.ui; fn = fieldnames(U)';
        for f = fn, x = U.(f{1}); if isa(x, 'matlab.ui.control.Table'), fprintf('Structure.%s: %d x %d\n', f{1}, size(x.Data, 1), size(x.Data, 2)); end, end
        disp(U.summary.Data); disp(U.kTable.Data); disp(U.cases.Data);
        fprintf('colour modes: %s\n', strjoin(string(U.colour.Items), ' | '));
        for key = U.colour.ItemsData, U.colour.Value = key{1}; U.colour.ValueChangedFcn([], []); drawnow; fprintf('  colour %s: %d children, status "%s"\n', string(key{1}), numel(U.ax3.Children), app1.statusText()); end
        U = app1.pages.Corners.ui; for f = fieldnames(U)', x = U.(f{1}); if isa(x, 'matlab.ui.control.Table'), fprintf('Corners.%s: %d x %d\n', f{1}, size(x.Data, 1), size(x.Data, 2)); end, end
        U = app1.pages.Export.ui; for f = fieldnames(U)', x = U.(f{1}); if isa(x, 'matlab.ui.control.Table'), fprintf('Export.%s: %d x %d\n', f{1}, size(x.Data, 1), size(x.Data, 2)); end, end
        disp(U.summary.Data); disp(U.flags.Data(1:min(end, 6), 1:2));
        I1 = app1.pages.IntakeExhaust.ui; disp(I1.table.Data(:, 1:5));
        delete(app1);
    catch e, disp(getReport(e, 'extended', 'hyperlinks', 'off')); try, delete(app1); catch, end
    end
end
