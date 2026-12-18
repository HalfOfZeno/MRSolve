% rad_AB_r0.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad; queue job e059) - radiator Config A vs B1 / B2 (Bin Jumah BJ 16170 'BOOST') on the body-aero BA1 car,
% for the bodywork-r1 agent. Tracked code used read-only: aero/aeroCooling*, aeroBodyDrag, aeroMapParts, fsScoreCar; study helpers from runs/_dev/body/work/helpers.
% Cooling: the BA1 design point (endurance course 9 trace, 45 C ambient, 100 C coolant in, plain water, 0.65 kg/s); Q_avg >= 25 kW.
% SERIES correction (not in aeroCoolingDesign, which treats n cores as identical at 100 C each, i.e. parallel with 0.65 kg/s EACH):
%   core 2 inlet = 100 C - Q1 / (mw cp_w), cp_w 4186; same air speed table. BA1-as-modelled (parallel) is reported for reference.
% Body drag: aeroBodyDefaults pods replaced by the agent's frontal areas, Cd_pod 0.20 on (frontal - inlet) (aeroBodyDrag); BA1 floor (b015 FBA1).
% Mass rows (agent): 'Radiator + cooling' replaced; 'Undertray, sidepods, bodywork' = BA1 row + delta.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; BD = fullfile(R0_, 'runs', '_dev', 'body'); W_ = fullfile(BD, 'work'); cd(R0_);
addpath(fullfile(W_, 'helpers'), '-begin'); rehash; OUTD = 'C:\MR003_CAD\radiator'; if ~isfolder(OUTD), mkdir(OUTD); end
fprintf('which aeroCoolingDuct: %s | bodyBuildCar: %s\n', which('aeroCoolingDuct'), which('bodyBuildCar'));
Lc = load(fullfile(W_, 'base_car.mat')); car0 = Lc.car0; info0 = Lc.info0;
Ll = load(fullfile(W_, 'base_laps.mat')); fl_ = fieldnames(Ll); L0 = []; for k = 1:numel(fl_), if isstruct(Ll.(fl_{k})) && isfield(Ll.(fl_{k}), 'endurance'), L0 = Ll.(fl_{k}); end, end
if isempty(L0), error('rad:laps', 'no struct with .endurance in base_laps.mat (fields %s)', strjoin(fl_', ',')); end
Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(W_, 'b015_BA1.mat')); dzBA1 = Lb.dzBA1; FBA1 = Lb.FBA1; tr = dzBA1.trace; nE = numel(L0.endurance);
fprintf('BA1 shadow record: capped %.3f uncapped %.4f FSG %.4f; endurance courses %d\n', Lb.SBA1.pointsCapped.total, Lb.SBA1.pointsUncapped.total, Lb.SBA1.stretch.pointsCapped.total, nE);
cpw = 4186;
cdA = aeroCoolingDefaults(struct('core', struct('W', 0.33, 'H', 0.35, 'Fd', 0.032)));   % BA1 core (18 FPI default fin set)
cdB = aeroCoolingDefaults(struct('core', struct('W', 0.305, 'H', 0.23, 'Fd', 0.051, 'Fp', 25.4e-3 / 16)));   % BJ 16170 core [A]: 305 x 230 x 51, 16 FPI
fprintf('core A: Fp %.3f mm, %.0f x %.0f x %.0f | core B: Fp %.3f mm, %.0f x %.0f x %.0f\n', 1e3 * cdA.core.Fp, 1e3 * cdA.core.W, 1e3 * cdA.core.H, 1e3 * cdA.core.Fd, 1e3 * cdB.core.Fp, 1e3 * cdB.core.W, 1e3 * cdB.core.H, 1e3 * cdB.core.Fd);
Vall = []; for k = 1:nE, Vall = [Vall; L0.endurance{k}.V(:)]; end, Vt = linspace(max(min(Vall), 1), max(Vall), 16)'; %#ok<AGROW>
rho = 101325 / (287.05 * 318.15); q20 = 0.5 * rho * 400;
CF = struct('name', {}, 'cd', {}, 'n', {}, 'series', {}, 'rin', {}, 'rex', {}, 'podA', {}, 'inlet', {}, 'mRow', {}, 'dBody', {}, 'yRad', {});
CF(end + 1) = struct('name', 'A_BA1asModelled', 'cd', cdA, 'n', 2, 'series', false, 'rin', 0.6, 'rex', 0.45, 'podA', [NaN NaN], 'inlet', [1 1], 'mRow', NaN, 'dBody', 0, 'yRad', 0);
CF(end + 1) = struct('name', 'A', 'cd', cdA, 'n', 2, 'series', true, 'rin', 0.0693 / (0.33 * 0.35), 'rex', 0.0520 / (0.33 * 0.35), 'podA', [0.150 0.150], 'inlet', [1 1], 'mRow', 11.2, 'dBody', 0.6, 'yRad', 0);
for rin = [0.35 0.6 0.8], for rex = [0.30 0.45 0.60]
    CF(end + 1) = struct('name', sprintf('B1_in%.2f_ex%.2f', rin, rex), 'cd', cdB, 'n', 1, 'series', false, 'rin', rin, 'rex', rex, 'podA', [0.125 0.125], 'inlet', [1 0], 'mRow', 6.3, 'dBody', -0.3, 'yRad', NaN); %#ok<SAGROW>
    CF(end + 1) = struct('name', sprintf('B2_in%.2f_ex%.2f', rin, rex), 'cd', cdB, 'n', 2, 'series', true, 'rin', rin, 'rex', rex, 'podA', [0.125 0.125], 'inlet', [1 1], 'mRow', 11.9, 'dBody', 0.2, 'yRad', 0); %#ok<SAGROW>
end, end
res = struct([]);
for j = 1:numel(CF)
    f = CF(j); cdj = f.cd; Ac = cdj.core.W * cdj.core.H; cdj.Ain_m2 = f.rin * Ac; cdj.Aex_m2 = f.rex * Ac;
    o = radCool(cdj, f.n, f.series, Vt, false); Qc = zeros(nE, 1); for k = 1:nE, Qc(k) = radLapAvg(Vt, o.Q, L0.endurance{k}.t, L0.endurance{k}.V); end
    [Q9, Q9min] = radLapAvg(Vt, o.Q, tr.t, tr.V); o8 = radCool(cdj, f.n, f.series, 8, false); o8f = radCool(cdj, f.n, f.series, 8, true); o20 = radCool(cdj, f.n, f.series, 20, false); oS = radCool(cdj, f.n, f.series, 0.05, true);
    Vf0 = 0.25 / Ac; s1 = aeroCoolingCore(Vf0, cdj.core, cdj.Tamb_K, cdj.Tw_K, cdj.mw_kgps); Qs = s1.Q;   % standstill: 0.25 m3/s through EACH core (agent's fan assumption)
    if f.n == 2, if f.series, s2 = aeroCoolingCore(Vf0, cdj.core, cdj.Tamb_K, cdj.Tw_K - s1.Q / (cdj.mw_kgps * cpw), cdj.mw_kgps); else, s2 = s1; end, Qs = Qs + s2.Q; end
    res(j).name = f.name; res(j).Q9 = Q9 / 1e3; res(j).Q9min = Q9min / 1e3; res(j).Qcourse = Qc' / 1e3; res(j).Q8 = o8.Q / 1e3; res(j).Q8fan = o8f.Q / 1e3; res(j).Qstand_fanModel = oS.Q / 1e3; res(j).Qstand_025 = Qs / 1e3; %#ok<SAGROW>
    res(j).Vf20 = o20.Vf; res(j).Vex20 = o20.Vex; res(j).CdAcool = o20.D / q20; res(j).Ain = cdj.Ain_m2; res(j).Aex = cdj.Aex_m2; res(j).ok = Q9 >= 25e3; res(j).cd = cdj; res(j).f = f;
    podA = f.podA; res(j).CdApods = 0.20 * sum(max(podA - [cdj.Ain_m2 cdj.Ain_m2] .* f.inlet, 0)) * 1.05;
    fprintf('%-18s Q9 %5.1f kW (min %4.1f) | 11 courses %4.1f-%4.1f | Q8 %4.1f (fan %4.1f) | standstill fan-model %4.1f, 0.25 m3/s %4.1f | Vf20 %.2f Vex20 %.2f | CdA cool %.4f pods %.4f | Ain %.4f Aex %.4f | %s\n', f.name, Q9 / 1e3, Q9min / 1e3, min(Qc) / 1e3, max(Qc) / 1e3, o8.Q / 1e3, o8f.Q / 1e3, oS.Q / 1e3, Qs / 1e3, o20.Vf, o20.Vex, res(j).CdAcool, res(j).CdApods, cdj.Ain_m2, cdj.Aex_m2, char(string(res(j).ok)));
end
nm_ = {res.name}; pick = [find(strcmp(nm_, 'A_BA1asModelled')), find(strcmp(nm_, 'A'))];
for fam = {'B1_', 'B2_'}
    k = find(startsWith(nm_, fam{1}) & [res.ok]);
    if isempty(k), k = find(startsWith(nm_, fam{1})); [~, b] = max([res(k).Q9]); fprintf('%s: NO feasible inlet / exit (best Q9 %.1f kW) - scoring the highest-Q one\n', fam{1}, res(k(b)).Q9); pick(end + 1) = k(b); continue, end %#ok<AGROW>
    [~, b] = min([res(k).CdAcool] + [res(k).CdApods]); pick(end + 1) = k(b); %#ok<AGROW>
end
SC = struct([]);
for j = pick
    f = res(j).f;
    if strcmp(f.name, 'A_BA1asModelled'), [cj, rj] = bodyBuildCar(car0, info0, dzBA1); mcj = cj.mass.components; rj.mRad = mcj(strncmp({mcj.name}, 'Radiator', 8)).mass_kg; rj.mBody = mcj(strncmp({mcj.name}, 'Undertray', 9)).mass_kg;
    else, [cj, rj] = radBuild(car0, info0, tr, FBA1, f, res(j).cd, res(j).CdAcool); end
    t0 = tic; S = fsScoreCar(cj, ctx, 'qss');
    SC(end + 1).name = f.name; SC(end).S = S; SC(end).rec = rj; SC(end).j = j; %#ok<SAGROW>
    fprintf('SCORE %-18s mass %.2f (rad row %.2f, body row %.2f) | static ClA %.4f CdA %.4f CoP %.4f | capped %.3f uncapped %.4f FSG %.4f | times %s (%.0f s)\n', f.name, rj.mass, rj.mRad, rj.mBody, rj.static, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, mat2str(round(S.times(:)', 3)), toc(t0));
end
jA = find(strcmp(nm_, 'A')); f = res(jA).f; f.dBody = f.dBody + 1; [cj, ~] = radBuild(car0, info0, tr, FBA1, f, res(jA).cd, res(jA).CdAcool); S1 = fsScoreCar(cj, ctx, 'qss'); SA = SC(strcmp({SC.name}, 'A')).S;
dkg = [S1.pointsCapped.total - SA.pointsCapped.total, S1.pointsUncapped.total - SA.pointsUncapped.total, S1.stretch.pointsCapped.total - SA.stretch.pointsCapped.total];
fprintf('d(points)/dkg on A (bodywork row +1 kg): capped %+.3f uncapped %+.3f FSG %+.3f per kg\n', dkg);
save(fullfile(R0_, 'runs', '_dev', 'mhb', 'rad', 'e059_rad_AB.mat'), 'res', 'SC', 'dkg', '-v7.3');
fo = fopen(fullfile(OUTD, 'MRSolve_cooling_AB_r0.txt'), 'w');
fprintf(fo, 'MR003 radiator Config A vs B1 / B2 - MRSolve cooling + full score (queue job e059, runs/_dev/mhb/rad/rad_AB_r0.m, %s)\n', char(datetime('now')));
fprintf(fo, 'Base: body-aero BA1 car (runs/_dev/body b015: BA1 574.746 / 611.278 / 417.879), endurance course 9 trace, 45 C ambient, 100 C coolant in, plain water, 0.65 kg/s, requirement Q_avg >= 25 kW.\n');
fprintf(fo, 'Model: aeroCoolingDuct / aeroCoolingCore (tracked aero/; Chang & Wang louvered fin, eps-NTU, Katz / Hucho duct balance). SERIES cores: core 2 inlet = 100 C - Q1/(mw cp). Pods: Cd 0.20 x (frontal - inlet) x 1.05 interference (aeroBodyDrag).\n');
fprintf(fo, 'ASSUMED (agent): BJ 16170 core 305 W x 230 H x 51 D, 16 FPI, BA1 louver set; masses and bodywork deltas as given; fan 0.25 m3/s per core at standstill. Fan-model column: 250 Pa shut-off / 0.40 m3/s linear curve (aeroCoolingDefaults reserve fan).\n\n');
fprintf(fo, 'config,series,inlet_m2,exit_m2,Qavg_course9_kW,Qmin_course9_kW,Qavg_11courses_min_kW,Qavg_11courses_max_kW,Q_8mps_ram_kW,Q_8mps_fan_kW,Q_standstill_fanModel_kW,Q_standstill_0p25m3s_kW,Vface_20mps,Vexit_20mps,CdA_cooling_m2,CdA_pods_m2,meets_25kW\n');
for j = 1:numel(res), r = res(j); fprintf(fo, '%s,%d,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%d\n', r.name, r.f.series, r.Ain, r.Aex, r.Q9, r.Q9min, min(r.Qcourse), max(r.Qcourse), r.Q8, r.Q8fan, r.Qstand_fanModel, r.Qstand_025, r.Vf20, r.Vex20, r.CdAcool, r.CdApods, r.ok); end
fprintf(fo, '\nScored (fsScoreCar qss, FS2027_ctx_v2c):\nconfig,total_mass_kg,radiator_row_kg,bodywork_row_kg,static_ClA,static_CdA,static_CoP,capped,uncapped,FSG_capped,t_accel,t_skidpad,t_autocross,t_endurance_lap\n');
for q = 1:numel(SC), r = SC(q).rec; S = SC(q).S; tt = S.times(:)'; fprintf(fo, '%s,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.3f,%.4f,%.4f,%s\n', SC(q).name, r.mass, r.mRad, r.mBody, r.static, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, strjoin(arrayfun(@(x) sprintf('%.3f', x), tt, 'UniformOutput', false), ',')); end
fprintf(fo, '\nd(points)/dkg (config A, bodywork row +1 kg): capped %+.3f, uncapped %+.3f, FSG %+.3f per kg\n', dkg);
fprintf(fo, 'Per-course Q_avg (kW), courses 1..%d:\n', nE); for j = 1:numel(res), fprintf(fo, '%s,%s\n', res(j).name, strjoin(arrayfun(@(x) sprintf('%.2f', x), res(j).Qcourse, 'UniformOutput', false), ',')); end
fclose(fo); fprintf('wrote %s\n', fullfile(OUTD, 'MRSolve_cooling_AB_r0.txt'));

function o = radCool(cd, n, series, Vs, fanOn)
if fanOn, cd.fan.dp0_Pa = 250; cd.fan.Q0_m3ps = 0.40; else, cd.fan.dp0_Pa = 0; end
o = struct('Q', zeros(size(Vs)), 'D', zeros(size(Vs)), 'Vf', zeros(size(Vs)), 'Vex', zeros(size(Vs)));
for i = 1:numel(Vs)
    r1 = aeroCoolingDuct(Vs(i), cd); Q = r1.Q; D = r1.D;
    if n == 2
        if series, c2 = cd; c2.Tw_K = cd.Tw_K - r1.Q / (cd.mw_kgps * 4186); r2 = aeroCoolingDuct(Vs(i), c2); else, r2 = r1; end
        Q = Q + r2.Q; D = D + r2.D;
    end
    o.Q(i) = Q; o.D(i) = D; o.Vf(i) = r1.Vf; o.Vex(i) = r1.Vex;
end
end
function [Qa, Qmin] = radLapAvg(Vt, Qt, t, V)
t = t(:); V = V(:); dt = diff(t); Vm = 0.5 * (V(1:end - 1) + V(2:end)); Ql = interp1(Vt, Qt, min(max(Vm, Vt(1)), Vt(end)), 'pchip'); Qa = sum(Ql .* dt) / sum(dt); Qmin = min(Ql);
end
function [c, rec] = radBuild(car0, info0, tr, FBA1, f, cd, CdAcool)
[c, rec] = bodyBuildCar(car0, info0, struct('trace', tr, 'floor', FBA1));
P = rec.P; bp = aeroBodyDefaults(c);
for s = 1:2, if ~isnan(f.podA(s)), bp.pods(s).A_front_m2 = f.podA(s); end, bp.pods(s).A_inlet_m2 = cd.Ain_m2 * f.inlet(s); end
B = aeroBodyDrag(c, bp); P.body = struct('CdA', B.CdA + CdAcool, 'z_m', (B.CdA * B.z_m + CdAcool * 0.22) / (B.CdA + CdAcool));
mc = c.mass.components; nm = {mc.name}; kR = find(strncmp(nm, 'Radiator', 8)); kB = find(strncmp(nm, 'Undertray', 9));
if ~isnan(f.mRow), mc(kR).mass_kg = f.mRow; end
if ~isnan(f.yRad), mc(kR).y_mm = f.yRad; end
mc(kB).mass_kg = mc(kB).mass_kg + f.dBody; c.mass.components = mc;
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', info0.hFW0, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', info0.hFW0, 'BA0');
m = c.aero.maps.full; iF = find(m.hF_mm == 35); iR = find(m.hR_mm == 45); rec.static = [m.ClA(iF, iR) m.CdA(iF, iR) m.CoP(iF, iR)]; rec.P = P; rec.B = B;
rec.mass = sum([mc.mass_kg]); rec.mRad = mc(kR).mass_kg; rec.mBody = mc(kB).mass_kg;
end
