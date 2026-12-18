% job_lap_traces.m (20 Nov 2026, dash2 shadow): the suite scorer's laps WITH telemetry for MR003A, two aero builds:
%   'revA'  = the r6.2 score record (runs/_dev/mrq/done/c050.m car; must give 574.96 / 604.69, times 3.814 4.783 69.149 66.953)
%   'RB'    = aero rev B RB (runs/_dev/mhb/mrq/done/e020.m; must give 575.00 / 605.761 / stretch 413.502, times 3.823 4.777 69.092 66.916)
% Both cars: frame r6.2 mass and K (31.48 kg, K 777), F04G + R05B, context data/scoring/FS2027_ctx_v2c.mat (FS Alpe Adria 2026 CV; FSG 2026 EV stretch).
% Each car: S = fsScoreCar(car, ctx, 'qss'); the totals and times are checked against the records above and the job STOPS
% (writes nothing) on a mismatch. Then L = fsLapTraces(car, ctx, S) (autocross / endurance courses) and accel / skidpad
% with the scorer's own steps (fsEventTimesQSS lines 21-24) through IDENTICAL copies of two private scoring functions
% (scoring/private/fsApplyScoringConventions.m, fsQssVehicle.m -> lap/shadow/). Every lap time must equal S.timesRaw.
% Track x / y: from the track struct (fields x / y) when present, else integrated from its curvature (flagged per event).
% WRITES runs/_dev/dash2/lap/MR003A_traces_dash.mat (cars, meta) and lap/csv/<car>_<event>[_<course>].csv, lap/csv/<car>_events.csv.
% (MR003A_traces.mat is the other agent's file of job mhb e022, a different layout: go_01.m converts it when it exists.)
% Run in a queue MATLAB with the suite set up (setup.m). Reads only, writes only into runs/_dev/dash2/lap. ~6 min.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); LD = fullfile(R0, 'runs', '_dev', 'dash2', 'lap'); SD = fullfile(LD, 'shadow'); CD = fullfile(LD, 'csv');
if ~isfolder(SD), mkdir(SD); end, if ~isfolder(CD), mkdir(CD); end
for f_ = {'fsApplyScoringConventions.m', 'fsQssVehicle.m'}, copyfile(fullfile(R0, 'scoring', 'private', f_{1}), fullfile(SD, f_{1})); end
addpath(SD); A2 = fullfile(R0, 'runs', '_dev', 'aero2'); addpath(A2, '-begin');
sh = {'tube125','hosts','hosts2','hosts3','hosts4','hosts5','hosts6','hosts7','hosts8','hosts9'}; for k = 1:numel(sh), addpath(fullfile(R0,'runs','_dev',sh{k}),'-begin'); end
% ---- the car of c050 / e020 (identical lines)
E_ = load(fullfile(R0, 'runs', '_dev', 'cadpack', 'frame', 'r6p2_export_inputs.mat')); r62 = E_.r62; carN = E_.carN;
AD = fullfile(R0,'runs','_dev','aero_revA'); Qc = load(fullfile(R0,'runs','_cache','corners','c422c1c6fe704358.mat')); car = Qc.out.car;
Cc = load(fullfile(R0,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); famA = aeroMapFamily(fullfile(AD,'aero_map_MR003_revA_index.csv'));
c0 = car; mc = c0.mass.components; nm = {mc.name};
k = find(strcmp(nm,'Front wing')); mc(k).mass_kg = 2.36; mc(k).x_mm = -600; mc(k).z_mm = 160; k = find(strcmp(nm,'Rear wing')); mc(k).mass_kg = 4.10; mc(k).x_mm = 1766; mc(k).z_mm = 817;
k = find(strncmp(nm,'Chassis frame',13)); mc(k).mass_kg = r62.tubeKg + 0.08 * r62.hot; c0.chassis.torsionalStiffness_NmPerDeg = r62.R.K; c0.mass.components = mc;
c0.geometry.hpFront = carN.geometry.hpFront; c0.geometry.hpRear = carN.geometry.hpRear;
cA = c0; for cf = {'full','front','wings'}, try, cA.aero.maps.(cf{1}) = aeroMapSelect(famA, cf{1}, 90, 'M', 'M'); catch, end, end
% ---- rev B RB maps: the PP parameters of e020.m, unchanged
m0f = cA.aero.maps.full; m0w = cA.aero.maps.wings; P_ = struct();
P_.fw = struct('th',[-2.6 -1.3 0 1.3 2.6],'ClA',[0.9649 0.97592 0.98236 1.0017 1.0157],'CdAp',[0.067663 0.066912 0.067391 0.065782 0.066306],'CdAi',[0.1518 0.15263 0.15832 0.1626 0.16912],'xcp',[0.24804 0.24589 0.24457 0.24101 0.23832],'cx',0.47316,'dz',0.16056,'xle',-0.81916,'xlow',-0.73864,'b',1.420,'hcs',[0.08 0.1 0.112 0.13 0.15 0.171 0.2 0.24 0.27 0.3 0.35 0.4 0.5 0.6 0.8 1 1.5 2],'Ev',[3.3473 2.8439 2.629 2.3818 2.1772 2.0143 1.846 1.6812 1.5901 1.5176 1.4251 1.3567 1.263 1.2029 1.1319 1.0928 1.0469 1.028]);
P_.rw = struct('th',[-3 -1.5 0 1.5],'ClA',[2.024 2.1237 2.2149 2.2813],'CdA',[0.45273 0.48774 0.52241 0.5507],'xcp',[0.30009 0.29146 0.28416 0.27839],'le_x',1.49090,'zc',0.90255); P_.ut = [1.90 0.16 0.45 0.07]; P_.body = [0.50 0.35];
cB = cA; cB.aero.maps.full = a2Map(m0f, P_, 'full', 90, 'RB'); cB.aero.maps.wings = a2Map(m0w, P_, 'wings', 90, 'RB');
% ---- the demo car: RB with the FINAL frame r6.3b mass and stiffness (same lines as c050 with the r6.3b record; no other change)
F3 = fullfile(R0, 'runs', '_dev', 'frame2', 'r6p3b_final.mat'); SK3 = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\MR003_frame_r6p3b_skeleton.csv';
if isfile(F3)
    L3 = load(F3, 'r63b'); r63 = L3.r63b; kg3 = r63.tubeKg + 0.08 * r63.hot; K3 = r63.R.K; K3n = r63.Rn.K;
    src3 = sprintf('r63b.tubeKg %.3f + 0.08 x %d hot ends; K = r63b.R.K, front bosses pinned (engine out r63b.Rn.K %.1f)', r63.tubeKg, r63.hot, K3n);
    % the coordinator's scorer inputs for r6.3b (20 Nov 2026): frame row 31.912 kg, K 922.7 N m/deg; the record must give them
    if abs(kg3 - 31.912) > 0.0006 || abs(K3 - 922.7) > 0.06
        error('job_lap_traces:r63b', 'r63b gives frame %.4f kg / K %.2f, not the stated 31.912 kg / 922.7: nothing written.', kg3, K3);
    end
else
    sk_ = readlines(SK3); mt = @(key) sscanf(extractAfter(sk_(find(startsWith(sk_, "META," + key + ","), 1)), "META," + key + ","), '%f', 1);
    kg3 = mt("tube_kg") + mt("gusset_kg"); K3 = mt("K_Nm_per_deg"); src3 = 'r6p3b_final.mat NOT found: META tube_kg + gusset_kg and K_Nm_per_deg (leading numbers) of the r6.3b skeleton';
end
cC = cB; mc3 = cC.mass.components; k = find(strncmp({mc3.name}, 'Chassis frame', 13)); mc3(k).mass_kg = kg3; cC.mass.components = mc3; cC.chassis.torsionalStiffness_NmPerDeg = K3;
fprintf('demo car RB_r6p3b: frame %.3f kg (r6.2 %.3f), K %.1f N m/deg (r6.2 %.1f); car mass %.2f kg | %s\n', kg3, r62.tubeKg + 0.08 * r62.hot, K3, r62.R.K, sum([mc3.mass_kg]), src3);
% ---- expected (the records)
X = struct('name', {'revA', 'RB', 'RB_r6p3b'}, 'car', {cA, cB, cC}, 'note', {'aero rev A FW90 M/M, frame r6.2: the r6.2 score record (runs/_dev/cadpack/score_MR003A_r6p2_both.txt, job c050)', ...
    'aero rev B RB, frame r6.2 (runs/_dev/mhb/mrq/out/e020.txt)', sprintf('aero rev B RB, frame r6.3b (%.2f kg, K %.0f): NEW score', kg3, K3)}, ...
    'capped', {574.96, 575.00, NaN}, 'uncapped', {604.69, 605.761, NaN}, 'stretch', {412.63, 413.502, NaN}, ...
    'times', {[3.814 4.783 69.149 66.953], [3.823 4.777 69.092 66.916], NaN(1, 4)}, 'tolU', {0.006, 0.0006, NaN});
cars = struct('name', {}, 'note', {}, 'S', {}, 'events', {}, 'check', {});
for q = 1:numel(X)
    t0 = tic; S = fsScoreCar(X(q).car, ctx, 'qss');
    fprintf('%s: capped %.3f uncapped %.3f stretch %.3f times %s bars %s (%.0f s)\n', X(q).name, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, mat2str(round(S.times(:)', 3)), mat2str(round(S.bars)), toc(t0));
    ok = abs(S.pointsCapped.total - X(q).capped) < 0.006 && abs(S.pointsUncapped.total - X(q).uncapped) < X(q).tolU && abs(S.stretch.pointsCapped.total - X(q).stretch) < X(q).tolU ...
        && all(abs(round(S.times(:)', 3) - X(q).times) < 1e-9);
    if isnan(X(q).capped), ok = true; fprintf('  %s is a NEW score (no record to reproduce)\n', X(q).name); end
    if ~ok, error('job_lap_traces:mismatch', '%s does NOT reproduce its record (%s): nothing written.', X(q).name, X(q).note); end
    L = fsLapTraces(X(q).car, ctx, S);
    c = fsApplyScoringConventions(X(q).car, ctx.scoringCar); c.setup.arbFront_NmPerDeg = S.bars(1); c.setup.arbRear_NmPerDeg = S.bars(2); c.sim.ayScale = S.ayScale;
    [veh_, ggv_, c] = fsQssVehicle(c); ft = tracks_fsae(c.sim.mesh_m, veh_);
    rA = lap_sim(ft.accel, veh_, ggv_, c.sim.n_loops); rS = lap_sim(ft.skidpad, veh_, ggv_, c.sim.n_loops);
    chk = struct('event', {'accel', 'skidpad'}, 'lap_s', {rA.lap_time, rS.lap_time}, 'scored_s', {S.timesRaw.accel_s, S.timesRaw.skidpad_s});
    ca = S.courses.autocross; ce = S.courses.endurance;
    for k = 1:numel(L.autocross), chk(end + 1) = struct('event', ['autocross ' ca.slug{k}], 'lap_s', L.autocross{k}.lap_time, 'scored_s', S.timesRaw.autocross_s(k)); end %#ok<SAGROW>
    for k = 1:numel(L.endurance), chk(end + 1) = struct('event', ['endurance ' ce.slug{k}], 'lap_s', L.endurance{k}.lap_time, 'scored_s', S.timesRaw.endurance_s(k)); end %#ok<SAGROW>
    dmax = max(abs([chk.lap_s] - [chk.scored_s])); fprintf('  %d laps, largest difference to the scored times %.3g s\n', numel(chk), dmax);
    if dmax > 1e-9, error('job_lap_traces:laps', '%s: a re-run lap differs from the scored time by %.3g s: nothing written.', X(q).name, dmax); end
    % ---- events: telemetry channels + track x / y
    src = [{rA, ft.accel, 'accel', '', 'rule', 1}; {rS, ft.skidpad, 'skidpad', '', 'rule', 1}];
    for k = 1:numel(L.autocross), src(end + 1, :) = {L.autocross{k}, ctx.tracks.autocross{k}, 'autocross', ca.slug{k}, ca.kind{k}, ca.weight(k)}; end %#ok<SAGROW>
    for k = 1:numel(L.endurance), src(end + 1, :) = {L.endurance{k}, ctx.tracks.endurance{k}, 'endurance', ce.slug{k}, ce.kind{k}, ce.weight(k)}; end %#ok<SAGROW>
    ev = struct('event', {}, 'slug', {}, 'kind', {}, 'weight', {}, 'lap_time_s', {}, 's', {}, 't', {}, 'V', {}, 'lat_g', {}, 'long_g', {}, ...
        'throttle', {}, 'brake', {}, 'rpm', {}, 'gear', {}, 'x', {}, 'y', {}, 'xySource', {});
    for j = 1:size(src, 1)
        r = src{j, 1}; trk = src{j, 2}; s = r.s(:); n = numel(s); col = @(f) double(reshape(r.(f), [], 1));
        if isfield(trk, 'x') && isfield(trk, 'y'), xs = trk.x(:); ys = trk.y(:); xsrc = 'track x / y';
        else
            th = cumtrapz(trk.s(:), trk.kappa(:)); xs = cumtrapz(trk.s(:), cos(th)); ys = cumtrapz(trk.s(:), sin(th)); xsrc = 'DERIVED: integrated from the track curvature';
        end
        if numel(xs) ~= n, ts = trk.s(:); xs = interp1(ts, xs, s, 'linear', 'extrap'); ys = interp1(ts, ys, s, 'linear', 'extrap'); end
        tt = col('t'); if isfield(r, 't_timing_start'), tt = tt - r.t_timing_start; end
        ev(j) = struct('event', src{j, 3}, 'slug', src{j, 4}, 'kind', src{j, 5}, 'weight', src{j, 6}, 'lap_time_s', r.lap_time, 's', s, 't', tt, ...
            'V', col('V'), 'lat_g', col('lat_g'), 'long_g', col('long_g'), 'throttle', col('throttle'), 'brake', col('brake'), 'rpm', col('rpm'), 'gear', col('gear'), ...
            'x', xs, 'y', ys, 'xySource', xsrc);
        T_ = table(s, tt, ev(j).V, ev(j).V * 3.6, ev(j).lat_g, ev(j).long_g, ev(j).throttle, ev(j).brake, ev(j).rpm, ev(j).gear, xs, ys, ...
            'VariableNames', {'s_m', 't_s', 'V_mps', 'V_kph', 'lat_g', 'long_g', 'throttle', 'brake', 'rpm', 'gear', 'x_m', 'y_m'});
        nmc = X(q).name + "_" + string(src{j, 3}); if ~isempty(src{j, 4}), nmc = nmc + "_" + string(src{j, 4}); end
        writetable(T_, fullfile(CD, nmc + ".csv"));
    end
    E = table(string({ev.event})', string({ev.slug})', string({ev.kind})', [ev.weight]', [ev.lap_time_s]', 'VariableNames', {'event', 'course', 'kind', 'weight', 'lap_time_s'});
    writetable(E, fullfile(CD, X(q).name + "_events.csv"));
    Pm = S.pointsCapped.Pmax; if isstruct(Pm), Pm = Pm.dynamic; end
    P = table(string(S.eventNames(:)), S.times(:), S.Tmin(:), S.pointsCapped.perEvent(:), S.pointsUncapped.perEvent(:), Pm(:), S.stretch.pointsCapped.perEvent(:), ...
        'VariableNames', {'event', 'time_s', 'Tmin_s', 'capped', 'uncapped', 'Pmax', 'stretchCapped'});
    writetable(P, fullfile(CD, X(q).name + "_points.csv"));
    cars(q) = struct('name', X(q).name, 'note', X(q).note, 'S', S, 'events', {ev}, 'check', {chk});
    fprintf('  %s: %d events written; xy sources: %s\n', X(q).name, numel(ev), strjoin(unique({ev.xySource}), ' | '));
end
meta = struct('made', char(datetime('now')), 'job', 'runs/_dev/dash2/lap/job_lap_traces.m', 'ctx', 'FS2027_ctx_v2c', 'ctxHash', ctx.hash, 'TminSource', ctx.TminSource, ...
    'frame', sprintf('revA, RB: r6.2 mass and K (31.48 kg, K 777); RB_r6p3b: %.2f kg, K %.1f (%s)', kg3, K3, src3), 'corners', 'F04G + R05B'); %#ok<NASGU>
save(fullfile(LD, 'MR003A_traces_dash.mat'), 'cars', 'meta');
d = dir(fullfile(LD, 'MR003A_traces_dash.mat')); fprintf('MR003A_traces_dash.mat %.1f MB; csv files %d\n', d.bytes / 1e6, numel(dir(fullfile(CD, '*.csv'))));
