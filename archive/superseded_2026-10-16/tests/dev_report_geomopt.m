cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/report_geomopt.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
    S = load('tests/results/opt_both_car2.mat'); c3 = S.c3; c3.steering.rackTravel_mm = 140;
    t0 = tic;
    out = designReport(c3, struct('folder', 'reports/geom_opt_2026-10-06', 'title', 'v6 with the Phase 3 geometry (front 140 mm rack, rear toe link) - before setup optimization'));
    lg(sprintf('report written in %.0f s: %s (%d figures)', toc(t0), out.file, numel(out.figures)));
    hardpointsToXlsx(c3, 'reports/geom_opt_2026-10-06/hardpoints_geom_opt.xlsx');
    lg('CAD sheet written: reports/geom_opt_2026-10-06/hardpoints_geom_opt.xlsx');
catch ME
    lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
