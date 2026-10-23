% dev_run_p5a: mass model + structure + ranked (short) + merge tests (background)
setup;
here = fileparts(mfilename('fullpath')); root = fileparts(here);
t0 = tic;
r = [runtests(fullfile(root, 'lapsim', 'test_massModel.m')), runtests(fullfile(root, 'kinematics', 'test_structure.m')), ...
     runtests(fullfile(root, 'opt', 'test_ranked.m')), runtests(fullfile(root, 'lapsim', 'test_suite_merge.m')), runtests(fullfile(root, 'kinematics', 'test_instantAxis.m'))];
fid = fopen(fullfile(root, 'results', 'p5a.txt'), 'w');
fprintf(fid, 'p5a tests  %s  (%.1f s)\nPASSED %d  FAILED %d  INCOMPLETE %d  of %d\n', datestr(now), toc(t0), nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), numel(r));
for k = 1:numel(r)
    fprintf(fid, '%-6s %7.2fs  %s\n', char(string(r(k).Passed)), r(k).Duration, r(k).Name);
    if ~r(k).Passed && isfield(r(k).Details, 'DiagnosticRecord')
        for j = 1:numel(r(k).Details.DiagnosticRecord), fprintf(fid, '%s\n', r(k).Details.DiagnosticRecord(j).Report); end
    end
end
fclose(fid);
