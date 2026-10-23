cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/b1_tests.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
    r = runtests({'tests/lapsim/test_camber_model.m', 'tests/opt/test_optimizers.m', 'tests/lapsim/test_suite_merge.m', 'tests/kinematics/test_rulesGate.m', 'tests/cad/test_cad_roundtrip.m'});
    for k = 1:numel(r), lg(sprintf('%d  %6.2fs  %s', r(k).Passed, r(k).Duration, r(k).Name)); end
    f = r(~[r.Passed]);
    for k = 1:numel(f), d = f(k).Details.DiagnosticRecord; for j = 1:numel(d), lg(d(j).Report); end, end
    lg(sprintf('TOTAL %d passed / %d failed', nnz([r.Passed]), nnz(~[r.Passed])));
catch ME
    lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
try
    car = carDerive(carDefault(), 'standard', true); d = car.derived;
    lg(sprintf('solve %.1f s; front: trail %.1f kingpin %.1f apex %s incl %s heaveCam %.2f ground %.1f rimR %s rimA %s standoff %s', d.solveTime_s, d.trailFront_mm, d.linkageFront.kingpinLengthMm, mat2str(d.linkageFront.apexDeg,3), mat2str(d.linkageFront.pivotInclinationDeg,3), d.linkageFront.heaveCamberDeg, d.linkageFront.groundClearanceMm, mat2str(d.linkageFront.rimRadialMm,3), mat2str(d.linkageFront.rimAxialMm,3), mat2str(d.linkageFront.pickupStandoffMm,3)));
    lg(sprintf('rear: trail %.1f kingpin %.1f apex %s incl %s heaveCam %.2f ground %.1f', d.trailRear_mm, d.linkageRear.kingpinLengthMm, mat2str(d.linkageRear.apexDeg,3), mat2str(d.linkageRear.pivotInclinationDeg,3), d.linkageRear.heaveCamberDeg, d.linkageRear.groundClearanceMm));
    vp = carToVp(car); [hpF, ~] = carHardpoints(car);
    [c0, d0] = computeCornerDesignTargets(d.sweepFront, 'front', vp, struct('hp', hpF));
    lg(sprintf('front objective %.2f: trail score %.2f rim %.2f standoff %.2f; hard margins %s', c0, d0.scoreTrail, d0.scoreRim, d0.scoreStandoff, mat2str(d0.hardMargins, 2)));
    all = runAllEvents(car); lg(sprintf('events with the camber model: %.3f %.3f %.3f %.3f', all.accel.res.lap_time, all.skidpad.res.lap_time, all.autocross.res.lap_time, all.endurance.res.lap_time));
catch ME
    lg(['ERROR2: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
