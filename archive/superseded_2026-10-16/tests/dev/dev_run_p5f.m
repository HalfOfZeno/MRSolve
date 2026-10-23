% dev_run_p5f: hold mechanism + driveline + manufacturing + structure + steering + mass + CAD + aero + optimizers + ranked (background)
setup;
here = fileparts(mfilename('fullpath')); root = fileparts(here);
t0 = tic;
files = {fullfile(root, 'opt', 'test_fixed.m'), fullfile(root, 'lapsim', 'test_driveline.m'), fullfile(root, 'cad', 'test_manufacturing.m'), ...
         fullfile(root, 'kinematics', 'test_structure.m'), fullfile(root, 'kinematics', 'test_steering.m'), fullfile(root, 'lapsim', 'test_massModel.m'), ...
         fullfile(root, 'cad', 'test_cad_roundtrip.m'), fullfile(root, 'lapsim', 'test_aeroMap.m'), fullfile(root, 'opt', 'test_optimizers.m'), fullfile(root, 'opt', 'test_ranked.m')};
r = [];
for k = 1:numel(files)
    try
        r = [r, runtests(files{k})]; %#ok<AGROW>
    catch ME
        fprintf('runtests failed on %s: %s\n', files{k}, ME.message);
    end
end
fid = fopen(fullfile(root, 'results', 'p5f.txt'), 'w');
fprintf(fid, 'p5f tests  %s  (%.1f s)\nPASSED %d  FAILED %d  INCOMPLETE %d  of %d\n', datestr(now), toc(t0), nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), numel(r));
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
fprintf('p5f: %d passed, %d failed, %d incomplete (%.0f s)\n', nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]), toc(t0));
