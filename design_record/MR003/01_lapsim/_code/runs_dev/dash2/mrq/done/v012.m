format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); id = '20261119T221317_041378';
[st, tx] = system('start "MRSolve dashboard MR003A full" matlab -nosplash -r "cd(''C:\Users\yoges\Documents\FSAE_SimSuite''); setup; app = MRSolve([], ''20261119T221317_041378'');"'); fprintf('launch status %d %s\n', st, tx);
try
    fprintf('which MRSolve: %s\n', which('MRSolve'));
    app1 = MRSolve(RunStore(), id, '', struct('visible', false)); fprintf('banner: %s\n', app1.bannerText());
    for key = MRSolve.IMPLEMENTED
        app1.show(key{1}); drawnow; P1 = app1.pages.(key{1}); pp = P1.panel;
        axs = findall(pp, 'Type', 'axes'); nAx = 0; for a = 1:numel(axs), nAx = nAx + ~isempty(axs(a).Children); end
        tbs = findall(pp, 'Type', 'uitable'); nTb = 0; for a = 1:numel(tbs), nTb = nTb + ~isempty(tbs(a).Data); end
        fprintf('%-14s status "%s" | axes with content %d of %d | tables with rows %d of %d\n', key{1}, app1.statusText(), nAx, numel(axs), nTb, numel(tbs));
    end
    delete(app1);
catch e, disp(getReport(e, 'extended', 'hyperlinks', 'off')); try, delete(app1); catch, end
end
[st, tx] = system('git status --short -- app solveline tests docs'); disp(tx);
mrqStop = true;
