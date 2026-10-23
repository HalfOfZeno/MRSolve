cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
fid = fopen('tests/results/p3_check2.txt', 'w'); c = onCleanup(@() fclose(fid));
try
car = carDerive(carDefault(), 'standard');
t0 = tic; out = designReport(car, struct('folder', 'reports/dev_full', 'stability', true, 'sweep', true)); fprintf(fid, 'report %.0f s: %s, %d figures\n', toc(t0), out.file, numel(out.figures));
catch ME
fprintf(fid, 'ERROR: %s\n', ME.message); for k = 1:numel(ME.stack), fprintf(fid, '  %s line %d\n', ME.stack(k).name, ME.stack(k).line); end
end
fprintf(fid, 'DONE %s\n', char(datetime('now')));
