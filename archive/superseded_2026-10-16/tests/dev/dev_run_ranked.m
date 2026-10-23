% dev_run_ranked: run tests/opt/test_ranked.m and write a summary (background)
setup;
here = fileparts(mfilename('fullpath'));
t0 = tic;
r = runtests(fullfile(fileparts(here), 'opt', 'test_ranked.m'));
fid = fopen(fullfile(fileparts(here), 'results', 'ranked1.txt'), 'w');
fprintf(fid, 'test_ranked  %s  (%.1f s)\nPASSED %d  FAILED %d  INCOMPLETE %d  of %d\n', datestr(now), toc(t0), nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), numel(r));
for k = 1:numel(r)
    fprintf(fid, '%-6s %7.2fs  %s\n', char(string(r(k).Passed)), r(k).Duration, r(k).Name);
    if ~r(k).Passed && isfield(r(k).Details, 'DiagnosticRecord')
        for j = 1:numel(r(k).Details.DiagnosticRecord), fprintf(fid, '%s\n', r(k).Details.DiagnosticRecord(j).Report); end
    end
end
fclose(fid);
