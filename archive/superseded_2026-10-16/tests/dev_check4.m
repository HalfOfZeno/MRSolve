cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; clear transientStep_mex; setup;
fid = fopen('tests/results/review_check4.txt', 'w'); c = onCleanup(@() fclose(fid));
try
t0 = tic; transientCompile(); fprintf(fid, 'compile %.0f s\n', toc(t0));
car = carDerive(carDefault()); veh = build_vehicle(car); ggv = build_ggv(veh, 0:0.5:45); M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
tr = tracks_fsae(1, veh); o2 = struct('veh', veh, 'M', M, 'ggv', ggv);
res = transientLapSim(tr.accel, car, o2); L = res.transient;
fprintf(fid, 'ACCEL: %.3f (qss %.3f, ratio %.3f) top %.1f (qss %.1f) useMex %d\n', res.lap_time, res.qss.lap_time, res.lap_time/res.qss.lap_time, res.top_speed, res.qss.top_speed, M.useMex);
idx = find(L.t < 1.3); idx = idx(1:6:end);
for j = idx, fprintf(fid, '%5.2f V %5.1f thr %4.2f lim %4.2f kRL %6.3f FxRL %5.0f ax %5.2f\n', L.t(j), L.V(j), L.throttle(j), L.thrLim(j), L.kappa(3,j), L.Fx(3,j), L.ax(j)); end
res = transientLapSim(tr.skidpad, car, o2); s = res.transient.summary;
fprintf(fid, 'SKIDPAD: %.3f (qss %.3f, ratio %.3f) rms %.3f\n', res.lap_time, res.qss.lap_time, res.lap_time/res.qss.lap_time, s.pathErrorRms_m);
catch ME
fprintf(fid, 'ERROR: %s\n', ME.message); for k = 1:numel(ME.stack), fprintf(fid, '  %s line %d\n', ME.stack(k).name, ME.stack(k).line); end
end
fprintf(fid, 'DONE\n');
