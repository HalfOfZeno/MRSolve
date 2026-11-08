% dev_mr004_mex2 (4 Nov 2026): rebuild the transient MEX now that no batch MATLAB holds it, then the regression set touched
% by today's changes: transient (MEX vs MATLAB, review), ranked corner / actuation, the structure (corner member forces)
% and the MR003 frame tests.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
clear mex; t0 = tic;
try
    transientCompile(carMR004(struct('frame', false))); fprintf('compile %.0f s\n', toc(t0));
catch err
    fprintf('compile FAILED: %s\n', err.message);
end
tf = {fullfile('tests', 'lapsim', 'test_transient.m'), fullfile('tests', 'lapsim', 'test_transient_review.m'), ...
      fullfile('tests', 'opt', 'test_ranked.m'), fullfile('tests', 'kinematics', 'test_structure.m'), fullfile('tests', 'chassis', 'test_frameMR003.m')};
for k = 1:numel(tf)
    try
        r = runtests(fullfile(root, tf{k}));
        fprintf('%-40s passed %d failed %d incomplete %d\n', tf{k}, nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]));
        for q = find([r.Failed] | [r.Incomplete]), fprintf('   FAILED %s\n', r(q).Name); end
    catch err
        fprintf('%-40s ERROR %s\n', tf{k}, err.message);
    end
end
fprintf('MEX2 DONE %s\n', datestr(now));
