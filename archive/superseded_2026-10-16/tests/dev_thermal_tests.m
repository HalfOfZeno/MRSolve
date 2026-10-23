cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/thermal_tests.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
    r = runtests('tests/lapsim/test_transient_thermal.m');
    for k = 1:numel(r), lg(sprintf('%d  %6.2fs  %s', r(k).Passed, r(k).Duration, r(k).Name)); end
    f = r(~[r.Passed]);
    for k = 1:numel(f), d = f(k).Details.DiagnosticRecord; for j = 1:numel(d), lg(d(j).Report); end, end
    lg(sprintf('TOTAL %d passed / %d failed', nnz([r.Passed]), nnz(~[r.Passed])));
catch ME
    lg(['ERROR: ' ME.message]);
end
lg(['DONE ' char(datetime('now'))]);
