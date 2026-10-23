cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/quick_tests2.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
    r = runtests({'tests/opt/test_stability_gate.m', 'tests/cad/test_cad_roundtrip.m', 'tests/lapsim/test_transient_thermal.m', 'tests/lapsim/test_suite_merge.m', 'tests/opt/test_optimizers.m', 'tests/lapsim/test_transient_review.m'});
    for k = 1:numel(r), lg(sprintf('%d  %6.2fs  %s', r(k).Passed, r(k).Duration, r(k).Name)); end
    f = r(~[r.Passed]);
    for k = 1:numel(f), d = f(k).Details.DiagnosticRecord; for j = 1:numel(d), lg(d(j).Report); end, end
    lg(sprintf('TOTAL %d passed / %d failed', nnz([r.Passed]), nnz(~[r.Passed])));
    car = carDerive(carDefault(), 'standard'); d = car.derived;
    lg(sprintf('v6 at 80 mm: outer %.2f inner %.2f deg (full lock converged %d); toe at [-h 0 h] = %s', d.maxSteerOuter_deg, d.maxSteerInner_deg, d.steerFullLockConverged, mat2str(d.steerAtFullRack_deg, 4)));
    [need, hs] = hairpinSteerNeed(1535, 1220, car.geometry.overallWidth_m * 1000); lg(sprintf('hairpin need %.2f (outer no-slip %.2f, inner Ackermann %.2f)', need, hs.outerNoSlip_deg, hs.innerAckermann_deg));
    rep = checkRules(car); i = find(contains({rep.rows.name}, 'hairpin'), 1); lg(sprintf('rules row: %s = %.2f vs %.2f (%s) | %s', rep.rows(i).name, rep.rows(i).value, rep.rows(i).limit, mat2str(rep.rows(i).pass), rep.rows(i).note));
catch ME
    lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
