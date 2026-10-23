cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
fid = fopen('tests/results/p3_check.txt', 'w'); c = onCleanup(@() fclose(fid));
import matlab.unittest.TestSuite
try
s = TestSuite.fromFile('tests/opt/test_optimizers.m'); r = run(s); T = table(r);
for i = 1:height(T), fprintf(fid, '%-6s %6.2fs %s\n', string(T.Passed(i)), T.Duration(i), T.Name{i}); end
bad = r(~[r.Passed]); for k = 1:numel(bad), d = bad(k).Details; if isfield(d,'DiagnosticRecord'), for j = 1:numel(d.DiagnosticRecord), fprintf(fid, '%s\n', d.DiagnosticRecord(j).Report(1:min(1500,end))); end, end, end
catch ME
fprintf(fid, 'ERROR: %s\n', ME.message); for k = 1:numel(ME.stack), fprintf(fid, '  %s line %d\n', ME.stack(k).name, ME.stack(k).line); end
end
fprintf(fid, 'DONE %s\n', char(datetime('now')));
