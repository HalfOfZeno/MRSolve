% dev_mr004_mex (4 Nov 2026): rebuild transientStep_mex for the model struct with the MR004 fields (unsprung DOF option,
% road bumps), then re-run the MEX-vs-MATLAB test. The MEX is built for the 28-state model (DOF off, the default); a
% 36-state run falls back to MATLAB automatically (transientMexOk).
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
t0 = tic; transientCompile(carMR004(struct('frame', false))); fprintf('compile %.0f s\n', toc(t0));
r = runtests(fullfile(root, 'tests', 'lapsim', 'test_transient.m'), 'ProcedureName', 'testMexMatchesMatlab');
fprintf('MEX test: passed %d failed %d\n', nnz([r.Passed]), nnz([r.Failed]));
fprintf('MEX DONE %s\n', datestr(now));
