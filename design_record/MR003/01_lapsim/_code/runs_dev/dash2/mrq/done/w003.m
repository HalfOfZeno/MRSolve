% MR003A r6.2 score re-run exactly as runs/_dev/mrq/done/c050.m (score part), then the scorer's own laps with telemetry (fsLapTraces)
format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); F2 = fullfile(R0, 'runs', '_dev', 'frame2'); LD = fullfile(R0, 'runs', '_dev', 'dash2', 'lap'); if ~isfolder(LD), mkdir(LD); end
logf = fullfile(R0, 'runs', '_dev', 'dash2', 'progress.log'); lg = @(s) writelines(string(datetime('now')) + "  " + string(s), logf, 'WriteMode', 'append'); lg('w003 start');
L62 = load(fullfile(F2, 'r6p2_final.mat')); r62 = L62.r62; hot = r62.hot; carN = r62.car;
% ---- c050 lines 19-27, unchanged
root = R0; sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(root,'runs','_dev',sh{k}),'-begin'); end
AD = fullfile(root,'runs','_dev','aero_revA'); Qc = load(fullfile(root,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
Cc = load(fullfile(root,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); fam = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
c2 = car; for cf = {'full','front','wings'}, try, c2.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, 90, 'M', 'M'); catch, end, end
mc = c2.mass.components; nm = {mc.name};
k = find(strcmp(nm,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(nm,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
k = find(strncmp(nm,'Chassis frame',13)); mc(k).mass_kg = r62.tubeKg + 0.08 * hot; c2.chassis.torsionalStiffness_NmPerDeg = r62.R.K; c2.mass.components = mc;
c2.geometry.hpFront = carN.geometry.hpFront; c2.geometry.hpRear = carN.geometry.hpRear;
fprintf('car mass %.2f kg | ctx %s (%s, Tmin %s, hash %s)\n', sum([mc.mass_kg]), fc{1}, ctx.version, ctx.TminSource, ctx.hash);
t0 = tic; S = fsScoreCar(c2, ctx, 'qss'); tS = toc(t0); lg(sprintf('w003 scored %.0f s', tS));
fprintf('capped %.2f | uncapped %.2f | stretch capped %.2f | times %s | bars %s | %.0f s\n', S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, mat2str(round(S.times(:)', 3)), mat2str(round(S.bars)), tS);
ok = abs(S.pointsCapped.total - 574.96) < 0.006 && abs(S.pointsUncapped.total - 604.69) < 0.006 && all(abs(round(S.times(:)', 3) - [3.814 4.783 69.149 66.953]) < 1e-9);
fprintf('MATCHES the r6.2 record: %d\n', ok);
save(fullfile(LD, 'MR003A_r6p2_score.mat'), 'S', 'c2', 'ctx', 'tS');
if ok
    t0 = tic; L = fsLapTraces(c2, ctx, S);
    fprintf('fsLapTraces %.0f s | AX check max diff %.2g s | EN check max diff %.2g s\n', toc(t0), max(abs(diff(L.check.autocross_s))), max(abs(diff(L.check.endurance_s))));
    % accel and skidpad: the same two lines as fsEventTimesQSS (rule tracks sized for this car, car.sim.n_loops)
    c = fsApplyScoringConventions(c2, ctx.scoringCar); ft = tracks_fsae(c.sim.mesh_m, L.veh);
    rA = lap_sim(ft.accel, L.veh, L.ggv, c.sim.n_loops); rS = lap_sim(ft.skidpad, L.veh, L.ggv, c.sim.n_loops);
    fprintf('accel %.4f (scored %.4f) | skidpad %.4f (scored %.4f)\n', rA.lap_time, S.timesRaw.accel_s, rS.lap_time, S.timesRaw.skidpad_s);
    fprintf('lap_sim fields: %s\n', strjoin(fieldnames(rA), ' ')); fprintf('track fields: %s\n', strjoin(fieldnames(ctx.tracks.autocross{1}), ' ')); fprintf('accel track fields: %s\n', strjoin(fieldnames(ft.accel), ' '));
    tr = struct('accel', ft.accel, 'skidpad', ft.skidpad); tr.autocross = ctx.tracks.autocross; tr.endurance = ctx.tracks.endurance;
    fprintf('courses: AX %d, EN %d; slugs AX %s | EN %s\n', numel(L.autocross), numel(L.endurance), strjoin(string(S.courses.autocross.slug), ' '), strjoin(string(S.courses.endurance.slug), ' '));
    disp(S.courses.autocross); disp(S.courses.endurance);
    laps = struct('accel', rA, 'skidpad', rS); laps.autocross = L.autocross; laps.endurance = L.endurance; check = L.check; veh = L.veh; %#ok<NASGU>
    save(fullfile(LD, 'MR003A_r6p2_laps.mat'), 'laps', 'tr', 'check', 'S', '-v7.3');
    d = dir(fullfile(LD, 'MR003A_r6p2_laps.mat')); fprintf('saved %s %.1f MB\n', d.name, d.bytes / 1e6);
end
lg('w003 end');
