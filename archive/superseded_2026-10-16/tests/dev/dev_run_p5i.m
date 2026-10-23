% dev_run_p5i: rule-feature courses + Monte Carlo + robust objective; the solver-physics tests that moved to the new generator (background)
setup;
here = fileparts(mfilename('fullpath')); root = fileparts(here);
t0 = tic;
r = [runtests(fullfile(root, 'lapsim', 'test_ruleTracks.m')), runtests(fullfile(root, 'lapsim', 'test_solver_physics.m')), runtests(fullfile(root, 'opt', 'test_optimizers.m'))];
fid = fopen(fullfile(root, 'results', 'p5i.txt'), 'w');
fprintf(fid, 'p5i tests  %s  (%.1f s)\nPASSED %d  FAILED %d  INCOMPLETE %d  of %d\n', datestr(now), toc(t0), nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), numel(r));
for k = 1:numel(r)
    fprintf(fid, '%-6s %7.2fs  %s\n', char(string(r(k).Passed)), r(k).Duration, r(k).Name);
    if r(k).Failed || r(k).Incomplete
        d = r(k).Details;
        if isfield(d, 'DiagnosticRecord') && ~isempty(d.DiagnosticRecord)
            for q = 1:numel(d.DiagnosticRecord), fprintf(fid, '    %s\n', strrep(d.DiagnosticRecord(q).Report, newline, [newline '    '])); end
        end
    end
end
fclose(fid);
fprintf('p5i: %d passed, %d failed, %d incomplete (%.0f s)\n', nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), toc(t0));
