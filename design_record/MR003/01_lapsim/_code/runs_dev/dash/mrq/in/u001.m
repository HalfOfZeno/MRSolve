% PRIORITY: why the lead's dashboard (app = MRSolve, newest run) shows nothing. Hidden window, component tree only (no pixels).
format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); D2 = fullfile(R0,'runs','_dev','dash2');
logf = fullfile(D2, 'progress.log'); lg = @(s) writelines(string(datetime('now')) + "  " + string(s), logf, 'WriteMode', 'append');
lockf = fullfile(D2, 'u001.lock');
if isfile(lockf)
    disp('u001 already taken by the other queue instance');
else
    writelines(sprintf('pid %d', feature('getpid')), lockf); lg(sprintf('u001 start pid %d', feature('getpid')));
    S0 = RunStore(); T0 = S0.list(); fprintf('root %s | %d runs | newest %s (%s, %s, %s)\n', S0.root, height(T0), T0.runId{1}, T0.specId{1}, T0.solveline{1}, T0.status{1});
    tic; app0 = MRSolve(S0, '', '', struct('visible', false)); fprintf('MRSolve hidden opened in %.1f s | runA %s\nbanner: %s\n', toc, app0.runA, app0.bannerText()); lg('app open');
    R = S0.run(app0.runA); st = R.stages;
    fprintf('stages of run A: %s\n', strjoin(cellfun(@(a, b) [a ':' b], {st.name}, {st.status}, 'UniformOutput', false), ' '));
    keys = MRSolve.PAGES;
    for k = 1:numel(keys)
        tic; app0.show(keys{k}); drawnow; P0 = app0.pages.(keys{k}); nt = '';
        if isfield(P0, 'ui') && isfield(P0.ui, 'note'), nt = P0.ui.note.Text; end
        pp = P0.panel; u0 = pp.Units; pp.Units = 'pixels'; pos = round(pp.Position); pp.Units = u0;
        axs = findall(pp, 'Type', 'axes'); nAxFull = 0; for a = 1:numel(axs), nAxFull = nAxFull + ~isempty(axs(a).Children); end
        tbs = findall(pp, 'Type', 'uitable'); nTbFull = 0; for a = 1:numel(tbs), nTbFull = nTbFull + ~isempty(tbs(a).Data); end
        fprintf('%-14s implemented %d | %.1f s | status "%s" | axes with content %d of %d | tables with rows %d of %d | panel px %s | host inner %s | note "%s"\n', keys{k}, ...
            any(strcmp(MRSolve.IMPLEMENTED, keys{k})), toc, app0.statusText(), nAxFull, numel(axs), nTbFull, numel(tbs), mat2str(pos), mat2str(round(pp.Parent.InnerPosition)), nt);
        lg(['shown ' keys{k}]);
    end
    app0.show('Runs'); drawnow; pause(2);
    fprintf('Runs page: runs table %d rows, stages table %d rows, note "%s"\n', height(app0.pages.Runs.ui.runs.Data), height(app0.pages.Runs.ui.stages.Data), app0.pages.Runs.ui.note.Text);
    pp = app0.pages.Runs.panel; pp.Units = 'pixels'; fprintf('after 2 s: Runs panel px %s | host inner %s | fig %s\n', mat2str(round(pp.Position)), mat2str(round(pp.Parent.InnerPosition)), mat2str(app0.fig.Position)); pp.Units = 'normalized';
    delete(app0); lg('u001 end');
end
