% dev_mr004_regression (4 Nov 2026): the transient and ranked-optimiser test suites after the MR004 changes (36-state
% option, steadyStateTurn unsprung balance, rankedTargets / rankedActuationVariables / evaluateCornerR additions)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
files = {fullfile(root, 'tests', 'lapsim', 'test_transient.m'), fullfile(root, 'tests', 'lapsim', 'test_transient_thermal.m'), ...
         fullfile(root, 'tests', 'lapsim', 'test_transient_review.m'), fullfile(root, 'tests', 'opt', 'test_ranked.m')};
for k = 1:numel(files)
    t0 = tic;
    try
        r = runtests(files{k});
        fprintf('%-28s passed %d failed %d incomplete %d (%.0f s)\n', erase(files{k}, root), nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), toc(t0));
        for q = find([r.Failed]), fprintf('   FAILED %s\n', r(q).Name); end
    catch err
        fprintf('%-28s ERROR %s\n', erase(files{k}, root), err.message);
    end
end
fprintf('REGRESSION DONE %s\n', datestr(now));
