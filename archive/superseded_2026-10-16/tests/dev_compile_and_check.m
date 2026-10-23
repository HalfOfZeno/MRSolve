% recompile the MEX after the review fixes and write a physics check report
cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; clear transientStep_mex; setup;
fid = fopen('tests/results/review_check.txt', 'w'); c = onCleanup(@() fclose(fid));
t0 = tic; transientCompile(); fprintf(fid, 'compile %.0f s\n', toc(t0));
car = carDerive(carDefault()); veh = build_vehicle(car); ggv = build_ggv(veh, 0:0.5:45); M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
fprintf(fid, 'useMex %d nStates %d\n', M.useMex, M.nStates);
x = zeros(M.nStates,1); x(4)=0.01; x(13:16)=x(4)/M.R; [xd,o] = transientDerivs(x,[0 0 0 1 0 0 0],M);
fprintf(fid, 'rest: zdd %.2e phidd %.2e thdd %.2e sumFz %.3f (mg %.3f)\n', xd(10), xd(11), xd(12), sum(o.Fz), M.m*M.g);
% 1 g steady corner vs QSS loads
[d, b] = trimSteer(M, 14, 9.81); [ayS, N, o] = steadyStateTurn(M, 14, b, d);
[FL, FR, RL, RR] = four_corner_loads(veh, 0, 9.81, o.Fdown);
fprintf(fid, '1g @14: delta %.2f beta %.2f ay %.3f N %.2f | transient Fz [%s] | QSS [%s] | kappa [%s]\n', rad2deg(d), rad2deg(b), ayS, N, num2str(o.Fz,'%.0f '), num2str([FL FR RL RR],'%.0f '), num2str(o.kappaSS,'%.1e '));
for V = [10 14 20]
    t1 = tic; mmd = yawMomentDiagram(car, V, struct('veh', veh, 'M', M)); [aq,~,~] = ggv_lookup(V, ggv);
    asym = max(abs(mmd.ay_g + flipud(fliplr(mmd.ay_g))),[],'all');
    fprintf(fid, 'MMM V%d (%.1fs): limit %.3f g (QSS %.3f) K %.2f stabOrigin %.0f ctrl %.0f stabLimit %.0f asym %.1e nan %d\n', V, toc(t1), mmd.ayMaxTrim_g, aq/9.81, mmd.understeerGradient_degPerG, mmd.stabilityMoment_NmPerDeg, mmd.controlMoment_NmPerDeg, mmd.stabilityIndexAtLimit, asym, nnz(isnan(mmd.ay_g)));
end
o2 = struct('veh', veh, 'M', M, 'ggv', ggv);
tr = tracks_fsae(1, veh);
t1 = tic; res = transientLapSim(tr.skidpad, car, o2); s = res.transient.summary;
fprintf(fid, 'SKIDPAD (%.1fs): %.3f vs qss %.3f (ratio %.3f) pathRms %.3f max %.3f steer %.1f\n', toc(t1), res.lap_time, res.qss.lap_time, res.lap_time/res.qss.lap_time, s.pathErrorRms_m, s.maxPathError_m, s.maxSteer_deg);
t1 = tic; res = transientLapSim(tr.accel, car, o2); s = res.transient.summary;
fprintf(fid, 'ACCEL (%.1fs): %.3f vs qss %.3f (ratio %.3f) top %.1f (qss %.1f) maxSideslip %.2f\n', toc(t1), res.lap_time, res.qss.lap_time, res.lap_time/res.qss.lap_time, res.top_speed, res.qss.top_speed, s.maxSideslip_deg);
t1 = tic; res = transientLapSim(tr.autocross, car, o2); s = res.transient.summary;
fprintf(fid, 'AUTOX (%.1fs): %.3f vs qss %.3f (ratio %.3f) pathRms %.3f max %.3f off %d\n', toc(t1), res.lap_time, res.qss.lap_time, res.lap_time/res.qss.lap_time, s.pathErrorRms_m, s.maxPathError_m, s.offTrack);
t1 = tic; S = stabilitySuite(car, struct('veh', veh, 'M', M, 'ggv', ggv, 'quick', false)); fprintf(fid, 'SUITE %.1f s\n', toc(t1));
T = S.summary; for i = 1:height(T), fprintf(fid, '%-58s %9.2f %-8s %s\n', T.Metric{i}, T.Value(i), T.Unit{i}, T.Verdict{i}); end
for k = 1:numel(S.findings), fprintf(fid, '* %s\n', S.findings{k}); end
fprintf(fid, 'DONE %s\n', char(datetime('now')));
