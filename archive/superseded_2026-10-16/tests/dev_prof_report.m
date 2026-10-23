cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/prof_report.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
car = carDefault();
lg(sprintf('car name: %s', car.meta.name));
t0 = tic;
out = designReport(car, struct('folder', fullfile(pwd, 'reports', 'professor_20261005'), 'title', 'FSAE SimSuite progress report - baseline car (v6)'));
lg(sprintf('designReport done %.0f s: %s', toc(t0), out.file));
s = out.results.summary; lg(['summary vars: ' strjoin(string(s.Properties.VariableNames), ', ')]);
lg(evalc('disp(s)'));
save('tests/results/prof_report_out.mat', 'out');
% transient events on the same car
ct = car; ct.model = 'transient';
for ev = {'Skidpad', 'Acceleration'}
    try
        t1 = tic; r = runEvent(ct, ev{1}, struct());
        lg(sprintf('TRANSIENT %s: lap_time %.3f s (%.0f s wall)', ev{1}, r.res.lap_time, toc(t1)));
    catch ME2, lg(['TRANSIENT ' ev{1} ' failed: ' ME2.message]); end
end
catch ME
lg(['ERROR ' getReport(ME, 'extended', 'hyperlinks', 'off')]);
end
lg(sprintf('DONE %s', char(datetime('now'))));
