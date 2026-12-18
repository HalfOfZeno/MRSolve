rehash; addpath(genpath(fullfile(pwd,'app'))); 
for t = {'tests/app/test_viz_readonly.m','tests/app/test_app_shell.m'}
  r = runtests(t{1}); fprintf('%s: passed=%d failed=%d incomplete=%d\n', t{1}, nnz([r.Passed]), nnz([r.Failed]), nnz([r.Incomplete]));
  for q = r(~[r.Passed]), fprintf('  FAIL %s\n', q.Name); try, disp(extractBefore([q.Details.DiagnosticRecord.Report ' '], min(1200, numel([q.Details.DiagnosticRecord.Report ' '])))); catch, end, end
end
