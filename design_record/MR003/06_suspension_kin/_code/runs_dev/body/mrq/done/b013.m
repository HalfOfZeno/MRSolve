% b013: shadow tests of the new code (runs/_dev/body/code first on the path)
rehash;
BD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\body'; addpath(fullfile(BD, 'code'), '-begin');
r = runtests(fullfile(BD, 'code', 'test_aero_body_floor_cooling.m'));
disp(table(r)); fprintf('SHADOW TESTS: %d passed, %d failed, %d incomplete\n', sum([r.Passed]), sum([r.Failed]), sum([r.Incomplete]));
for k = find([r.Failed]), fprintf('FAIL %s\n%s\n', r(k).Name, r(k).Details.DiagnosticRecord.Report); end
