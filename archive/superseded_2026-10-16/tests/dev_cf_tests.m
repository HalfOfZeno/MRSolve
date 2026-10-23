cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/cf_tests.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
    r = runtests({'tests/kinematics/test_closedForm.m'});
    for k = 1:numel(r), lg(sprintf('%d  %6.2fs  %s', r(k).Passed, r(k).Duration, r(k).Name)); end
    f = r(~[r.Passed]);
    for k = 1:numel(f), d = f(k).Details.DiagnosticRecord; for j = 1:numel(d), lg(d(j).Report); end, end
    lg(sprintf('TOTAL %d passed / %d failed', nnz([r.Passed]), nnz(~[r.Passed])));
catch ME
    lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
