cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; clear transientStep_mex; setup; transientCompile();
fid = fopen('tests/results/review_check5.txt', 'w'); c = onCleanup(@() fclose(fid));
try
car = carDerive(carDefault()); veh = build_vehicle(car); M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
fprintf(fid, 'launchRpm %g idle %g redline %g ratio1 %.2f Ie %g Iw %g sigmaX %g TbrakeMax %s\n', M.launchRpm, M.idleRpm, M.redline, M.ratio(1), M.Ie, M.Iw(1), M.sigmaX, num2str(M.TbrakeMax,'%.0f '));
x = zeros(M.nStates,1); x(4) = 0.3; x(13:16) = 0.3/M.R; dt = 0.002; t = 0;
fprintf(fid, '   t     V    om3   kSS3   k3    Fx3   Tdr3   rpm   Te  launching\n');
for i = 1:400
    [x, o] = transientStep_mex(x, [0 0.5 0 1 0 0 0], M, dt); t = t + dt;
    if mod(i, 10) == 0 && t < 0.42
        rpmW = 0.5*(x(15)+x(16)) * M.ratio(1) * 60/(2*pi);
        fprintf(fid, '%5.3f %5.2f %6.2f %6.3f %6.3f %6.0f %6.1f %6.0f %5.1f %d\n', t, x(4), x(15), o.kappaSS(3), o.kappa(3), o.Fx(3), o.Tdrive(3), o.rpm, o.Te, rpmW < M.launchRpm);
    end
end
tr = tracks_fsae(1, veh); ggv = build_ggv(veh, 0:0.5:45); o2 = struct('veh', veh, 'M', M, 'ggv', ggv);
res = transientLapSim(tr.accel, car, o2); fprintf(fid, 'ACCEL: %.3f (qss %.3f, ratio %.3f) top %.1f (qss %.1f)\n', res.lap_time, res.qss.lap_time, res.lap_time/res.qss.lap_time, res.top_speed, res.qss.top_speed);
res = transientLapSim(tr.skidpad, car, o2); s = res.transient.summary; fprintf(fid, 'SKIDPAD: %.3f (qss %.3f, ratio %.3f) rms %.3f\n', res.lap_time, res.qss.lap_time, res.lap_time/res.qss.lap_time, s.pathErrorRms_m);
catch ME
fprintf(fid, 'ERROR: %s\n', ME.message); for k = 1:numel(ME.stack), fprintf(fid, '  %s line %d\n', ME.stack(k).name, ME.stack(k).line); end
end
fprintf(fid, 'DONE\n');
