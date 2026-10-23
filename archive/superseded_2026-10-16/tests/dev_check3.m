cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup;
fid = fopen('tests/results/review_check3.txt', 'w'); c = onCleanup(@() fclose(fid));
try
car = carDerive(carDefault()); veh = build_vehicle(car); ggv = build_ggv(veh, 0:0.5:45); M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
tr = tracks_fsae(1, veh); o2 = struct('veh', veh, 'M', M, 'ggv', ggv, 'gripCorrection', false);
res = transientLapSim(tr.accel, car, o2); L = res.transient;
fprintf(fid, 'ACCEL base: %.3f (qss %.3f) top %.1f\n', res.lap_time, res.qss.lap_time, res.top_speed);
idx = round(linspace(1, numel(L.t), 25));
fprintf(fid, '   t     V    thr thrLim gear  rpm   kRL   kRR  kssRL  FxRL  FzRL  ax\n');
for j = idx, fprintf(fid, '%5.2f %5.1f %5.2f %5.2f %3d %6.0f %6.3f %6.3f %6.3f %6.0f %5.0f %5.2f\n', L.t(j), L.V(j), L.throttle(j), L.thrLim(j), L.gear(j), L.rpm(j), L.kappa(3,j), L.kappa(4,j), NaN, L.Fx(3,j), L.Fz(3,j), L.ax(j)); end
qs = res.qss; k = round(linspace(1, numel(qs.s), 10)); fprintf(fid, 'QSS: s %s\n V %s\n ax %s\n', num2str(qs.s(k),'%.0f '), num2str(qs.V(k),'%.1f '), num2str(qs.ax(k),'%.1f '));
catch ME
fprintf(fid, 'ERROR: %s\n', ME.message); for k = 1:numel(ME.stack), fprintf(fid, '  %s line %d\n', ME.stack(k).name, ME.stack(k).line); end
end
fprintf(fid, 'DONE\n');
