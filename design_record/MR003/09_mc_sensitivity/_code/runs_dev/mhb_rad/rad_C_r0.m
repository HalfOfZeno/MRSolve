% rad_C_r0.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad; queue job e060) - radiator Config C1 / C2 on the body-aero BA1 car (bodywork-r1 agent; inputs [A] as given).
% Same model as rad_AB_r0.m (aeroCoolingDuct / aeroCoolingCore, series correction, aeroBodyDrag pods, BA1 floor). NEW: inlet Cp0 / exit Cp per config, fan on in the lap table (C1),
% radiator component CG applied (fsScoreCar takes the car CG from car.mass.components x / y / z), extra body CdA (C1 roof scoop +0.006).
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; BD = fullfile(R0_, 'runs', '_dev', 'body'); W_ = fullfile(BD, 'work'); cd(R0_);
addpath(fullfile(W_, 'helpers'), '-begin'); rehash; OUTD = 'C:\MR003_CAD\radiator';
Lc = load(fullfile(W_, 'base_car.mat')); car0 = Lc.car0; info0 = Lc.info0;
Ll = load(fullfile(W_, 'base_laps.mat')); fl_ = fieldnames(Ll); L0 = []; for k = 1:numel(fl_), if isstruct(Ll.(fl_{k})) && isfield(Ll.(fl_{k}), 'endurance'), L0 = Ll.(fl_{k}); end, end
Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(W_, 'b015_BA1.mat')); dzBA1 = Lb.dzBA1; FBA1 = Lb.FBA1; tr = dzBA1.trace; nE = numel(L0.endurance);
mc0 = car0.mass.components; kR0 = find(strncmp({mc0.name}, 'Radiator', 8)); fprintf('base radiator component: %s %.2f kg at (%.0f, %.0f, %.0f)\n', mc0(kR0).name, mc0(kR0).mass_kg, mc0(kR0).x_mm, getfield_or(mc0(kR0), 'y_mm', NaN), mc0(kR0).z_mm);
cdA = aeroCoolingDefaults(struct('core', struct('W', 0.33, 'H', 0.35, 'Fd', 0.032)));
cdB = aeroCoolingDefaults(struct('core', struct('W', 0.305, 'H', 0.23, 'Fd', 0.051, 'Fp', 25.4e-3 / 16)));
Vall = []; for k = 1:nE, Vall = [Vall; L0.endurance{k}.V(:)]; end, Vt = linspace(max(min(Vall), 1), max(Vall), 16)'; %#ok<AGROW>
rho = 101325 / (287.05 * 318.15); q20 = 0.5 * rho * 400;
CF = struct('name', {}, 'cd', {}, 'n', {}, 'series', {}, 'rin', {}, 'rex', {}, 'podA', {}, 'inlet', {}, 'mRow', {}, 'dBody', {}, 'cg', {}, 'fanLap', {}, 'dCdA', {});
% A reference with the agent's stated CG (690, +-480 -> 0, 225)
CF(end + 1) = struct('name', 'A_cg', 'cd', cdA, 'n', 2, 'series', true, 'rin', 0.0693 / (0.33 * 0.35), 'rex', 0.0520 / (0.33 * 0.35), 'podA', [0.150 0.150], 'inlet', [1 1], 'mRow', 11.2, 'dBody', 0.6, 'cg', [690 0 225], 'fanLap', false, 'dCdA', 0);
c1 = cdB; c1.Cp0in = 0.45; c1.Cpex = -0.40;
for rin = [0.6 0.8 1.0], for rex = [0.45 0.6 0.8]
    CF(end + 1) = struct('name', sprintf('C1_in%.2f_ex%.2f', rin, rex), 'cd', c1, 'n', 1, 'series', false, 'rin', rin, 'rex', rex, 'podA', [0.080 0.080], 'inlet', [0 0], 'mRow', 6.8, 'dBody', 0.6 - 1.2, 'cg', [1420 260 640], 'fanLap', true, 'dCdA', 0.006); %#ok<SAGROW>
end, end
c2 = cdA; c2.Cp0in = 0.85; c2.Cpex = 0.0; c2.lean_deg = 60;
for rin = [0.6 0.8], for rex = [0.45 0.6 0.8]
    CF(end + 1) = struct('name', sprintf('C2_in%.2f_ex%.2f', rin, rex), 'cd', c2, 'n', 2, 'series', true, 'rin', rin, 'rex', rex, 'podA', [0.095 0.095], 'inlet', [1 1], 'mRow', 9.9, 'dBody', 0.6 - 0.4, 'cg', [1040 0 150], 'fanLap', false, 'dCdA', 0); %#ok<SAGROW>
end, end
res = struct([]);
for j = 1:numel(CF)
    f = CF(j); cdj = f.cd; Ac = cdj.core.W * cdj.core.H; cdj.Ain_m2 = f.rin * Ac; cdj.Aex_m2 = f.rex * Ac;
    o = radCool(cdj, f.n, f.series, Vt, f.fanLap); Qc = zeros(nE, 1); for k = 1:nE, Qc(k) = radLapAvg(Vt, o.Q, L0.endurance{k}.t, L0.endurance{k}.V); end
    [Q9, Q9min] = radLapAvg(Vt, o.Q, tr.t, tr.V); o8 = radCool(cdj, f.n, f.series, 8, false); o8f = radCool(cdj, f.n, f.series, 8, true); o20 = radCool(cdj, f.n, f.series, 20, f.fanLap); oS = radCool(cdj, f.n, f.series, 0.05, true);
    Vf0 = 0.25 / Ac; s1 = aeroCoolingCore(Vf0, cdj.core, cdj.Tamb_K, cdj.Tw_K, cdj.mw_kgps); Qs = s1.Q;
    if f.n == 2, s2 = aeroCoolingCore(Vf0, cdj.core, cdj.Tamb_K, cdj.Tw_K - s1.Q / (cdj.mw_kgps * 4186), cdj.mw_kgps); Qs = Qs + s2.Q; end
    res(j).name = f.name; res(j).Q9 = Q9 / 1e3; res(j).Q9min = Q9min / 1e3; res(j).Qcourse = Qc' / 1e3; res(j).Q8 = o8.Q / 1e3; res(j).Q8fan = o8f.Q / 1e3; res(j).Qstand_fanModel = oS.Q / 1e3; res(j).Qstand_025 = Qs / 1e3; %#ok<SAGROW>
    res(j).Vf20 = o20.Vf; res(j).Vex20 = o20.Vex; res(j).CdAcool = o20.D / q20; res(j).Ain = cdj.Ain_m2; res(j).Aex = cdj.Aex_m2; res(j).ok = Q9 >= 25e3; res(j).cd = cdj; res(j).f = f;
    res(j).CdApods = 0.20 * sum(max(f.podA - [cdj.Ain_m2 cdj.Ain_m2] .* f.inlet, 0)) * 1.05;
    fprintf('%-18s Q9 %5.1f kW (min %4.1f) | 11 courses %4.1f-%4.1f | Q8 %4.1f (fan %4.1f) | standstill fan-model %4.1f, 0.25 m3/s %4.1f | Vf20 %.2f Vex20 %.2f | CdA cool %.4f pods %.4f extra %.3f | Ain %.4f Aex %.4f | %s\n', f.name, Q9 / 1e3, Q9min / 1e3, min(Qc) / 1e3, max(Qc) / 1e3, o8.Q / 1e3, o8f.Q / 1e3, oS.Q / 1e3, Qs / 1e3, o20.Vf, o20.Vex, res(j).CdAcool, res(j).CdApods, f.dCdA, cdj.Ain_m2, cdj.Aex_m2, char(string(res(j).ok)));
end
nm_ = {res.name}; pick = find(strcmp(nm_, 'A_cg'));
for fam = {'C1_', 'C2_'}
    k = find(startsWith(nm_, fam{1}) & [res.ok]);
    if isempty(k), k = find(startsWith(nm_, fam{1})); [~, b] = max([res(k).Q9]); fprintf('%s: NO feasible inlet / exit (best Q9 %.1f kW) - scoring the highest-Q one\n', fam{1}, res(k(b)).Q9); pick(end + 1) = k(b); continue, end %#ok<AGROW>
    [~, b] = min([res(k).CdAcool] + [res(k).CdApods]); pick(end + 1) = k(b); fprintf('%s: feasible %s, scoring %s\n', fam{1}, strjoin(nm_(k), ' '), nm_{k(b)}); %#ok<AGROW>
end
SC = struct([]);
for j = pick
    f = res(j).f; [cj, rj] = radBuildC(car0, info0, tr, FBA1, f, res(j).cd, res(j).CdAcool + f.dCdA); t0 = tic; S = fsScoreCar(cj, ctx, 'qss');
    SC(end + 1).name = f.name; SC(end).S = S; SC(end).rec = rj; %#ok<SAGROW>
    fprintf('SCORE %-18s mass %.2f (rad row %.2f at %s, body row %.2f) | CG %s | static ClA %.4f CdA %.4f CoP %.4f | capped %.3f uncapped %.4f FSG %.4f | times %s (%.0f s)\n', f.name, rj.mass, rj.mRad, mat2str(f.cg), rj.mBody, mat2str(round(rj.cgCar, 1)), rj.static, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, mat2str(round(S.times(:)', 3)), toc(t0));
end
save(fullfile(R0_, 'runs', '_dev', 'mhb', 'rad', 'e060_rad_C.mat'), 'res', 'SC', '-v7.3');
fo = fopen(fullfile(OUTD, 'MRSolve_cooling_C_r0.txt'), 'a');
fprintf(fo, 'MR003 radiator Config C1 / C2 - MRSolve cooling + full score (queue job e060, runs/_dev/mhb/rad/rad_C_r0.m, %s)\n', char(datetime('now')));
fprintf(fo, 'Same base / model as MRSolve_cooling_AB_r0.txt. C1: one BJ 16170 [A core 305x230x51, 16 FPI], Cp0in 0.45, Cp_exit -0.40, fan ON in the lap table (250 Pa / 0.40 m3/s curve; fan power not charged), roof scoop +0.006 CdA, pods 0.080 m2 no inlet, mass row 6.8, bodywork BA1 - 0.6, CG (1420, 260, 640).\n');
fprintf(fo, 'C2: A twin cores, series, lean 60, Cp0in 0.85, Cp_exit 0.0, fan reserve (off in the lap table), pods 0.095 m2 with inlet, mass row 9.9, bodywork BA1 + 0.2, CG (1040, +-487 -> y 0, 150). A_cg = config A with the stated radiator CG (690, 0, 225). CG shifts ARE applied: fsScoreCar takes the car CG from the mass components.\n\n');
fprintf(fo, 'config,series,fan_in_lap,inlet_m2,exit_m2,Qavg_course9_kW,Qmin_course9_kW,Qavg_11courses_min_kW,Qavg_11courses_max_kW,Q_8mps_ram_kW,Q_8mps_fan_kW,Q_standstill_fanModel_kW,Q_standstill_0p25m3s_kW,Vface_20mps,Vexit_20mps,CdA_cooling_m2,CdA_pods_m2,CdA_extra_m2,meets_25kW\n');
for j = 1:numel(res), r = res(j); fprintf(fo, '%s,%d,%d,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.3f,%d\n', r.name, r.f.series, r.f.fanLap, r.Ain, r.Aex, r.Q9, r.Q9min, min(r.Qcourse), max(r.Qcourse), r.Q8, r.Q8fan, r.Qstand_fanModel, r.Qstand_025, r.Vf20, r.Vex20, r.CdAcool, r.CdApods, r.f.dCdA, r.ok); end
fprintf(fo, '\nScored (fsScoreCar qss, FS2027_ctx_v2c):\nconfig,total_mass_kg,radiator_row_kg,bodywork_row_kg,car_CG_x_mm,car_CG_y_mm,car_CG_z_mm,static_ClA,static_CdA,static_CoP,capped,uncapped,FSG_capped,t_accel,t_skidpad,t_autocross,t_endurance_lap\n');
for q = 1:numel(SC), r = SC(q).rec; S = SC(q).S; fprintf(fo, '%s,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.4f,%.4f,%.4f,%.3f,%.4f,%.4f,%s\n', SC(q).name, r.mass, r.mRad, r.mBody, r.cgCar, r.static, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, strjoin(arrayfun(@(x) sprintf('%.3f', x), S.times(:)', 'UniformOutput', false), ',')); end
fprintf(fo, 'Per-course Q_avg (kW), courses 1..%d:\n', nE); for j = 1:numel(res), fprintf(fo, '%s,%s\n', res(j).name, strjoin(arrayfun(@(x) sprintf('%.2f', x), res(j).Qcourse, 'UniformOutput', false), ',')); end
fprintf(fo, '\n'); fclose(fo); fprintf('appended %s\n', fullfile(OUTD, 'MRSolve_cooling_C_r0.txt'));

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
function [c, rec] = radBuildC(car0, info0, tr, FBA1, f, cd, CdAcool)
[c, rec] = bodyBuildCar(car0, info0, struct('trace', tr, 'floor', FBA1));
P = rec.P; bp = aeroBodyDefaults(c);
for s = 1:2, bp.pods(s).A_front_m2 = f.podA(s); bp.pods(s).A_inlet_m2 = cd.Ain_m2 * f.inlet(s); end
B = aeroBodyDrag(c, bp); zc = f.cg(3) / 1000; P.body = struct('CdA', B.CdA + CdAcool, 'z_m', (B.CdA * B.z_m + CdAcool * zc) / (B.CdA + CdAcool));
mc = c.mass.components; nm = {mc.name}; kR = find(strncmp(nm, 'Radiator', 8)); kB = find(strncmp(nm, 'Undertray', 9));
mc(kR).mass_kg = f.mRow; mc(kR).x_mm = f.cg(1); mc(kR).y_mm = f.cg(2); mc(kR).z_mm = f.cg(3);
mc(kB).mass_kg = mc(kB).mass_kg + f.dBody; c.mass.components = mc;
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', info0.hFW0, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', info0.hFW0, 'BA0');
m = c.aero.maps.full; iF = find(m.hF_mm == 35); iR = find(m.hR_mm == 45); rec.static = [m.ClA(iF, iR) m.CdA(iF, iR) m.CoP(iF, iR)]; rec.P = P; rec.B = B;
ms = [mc.mass_kg]; X = [[mc.x_mm]; arrayfun(@(q) getfield_or(q, 'y_mm', 0), mc); [mc.z_mm]]; rec.cgCar = (X * ms(:))' / sum(ms);
rec.mass = sum(ms); rec.mRad = mc(kR).mass_kg; rec.mBody = mc(kB).mass_kg;
end
