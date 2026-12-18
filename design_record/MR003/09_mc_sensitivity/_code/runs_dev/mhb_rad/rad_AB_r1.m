% rad_AB_r1.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad) - radiator A / B1 / B2 re-score with the CORRECTED bodywork r1 and radiator r1 mass rows (radiator agent request),
% same model as rad_AB_r0 (e059): BA1 car, course-9 trace, 45 C, 100 C in, 0.65 kg/s, SERIES cores, Q_avg >= 25 kW.
% (1) Config A exit sweep 0.0520..0.0640 m2 per pod (inlet 0.0693): Q_avg, smallest passing exit; A scored at 0.0560 (or the smallest passing exit if 0.0560 fails).
% (2) mass rows ABSOLUTE (agent, kg @ CG mm): radiator + cooling A 12.41 @ (742, 112, 214), B1 7.42 @ (692, 411, 216), B2 14.74 @ (692, 3, 212);
%     bodywork r1 A 15.01 @ (689, -4, 231), B1 14.06 @ (690, 11, 229), B2 14.60 @ (688, -4, 230) MINUS the seat shell 2.55 kg (it sits in the base car's
%     'Seat, pedals, controls, steering' row) at an ASSUMED seat-shell CG (640, 0, 230) [A]; Al / SS panels kept IN the bodywork row (basis stated in the output);
%     + LV tray / isolators 0.33 kg @ (1078, -413, 83) (ECU / BSPD masses already in the car).
% (3) pods: A 0.150 m2/side, inlet 0.0693; B 0.125/side, inlet 0.0561 (0.8 x face), exit 0.6 x face (e059 best-Q B set); B1 right side closed fairing 0.110 m2.
% (4) ITEM 6 r1: the item-6 car (mass_r6p3e.mat) with the A r1 radiator row, bodywork r1 row, LV tray and the A cooling drag at the scored exit -> mass_r6p3e_r1.mat.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; BD = fullfile(R0_, 'runs', '_dev', 'body'); W_ = fullfile(BD, 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad');
addpath(fullfile(W_, 'helpers'), '-begin'); rehash; OUTD = 'C:\MR003_CAD\radiator'; if ~isfolder(OUTD), mkdir(OUTD); end
Lc = load(fullfile(W_, 'base_car.mat')); car0 = Lc.car0; info0 = Lc.info0;
Ll = load(fullfile(W_, 'base_laps.mat')); fl_ = fieldnames(Ll); L0 = []; for k = 1:numel(fl_), if isstruct(Ll.(fl_{k})) && isfield(Ll.(fl_{k}), 'endurance'), L0 = Ll.(fl_{k}); end, end
Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(W_, 'b015_BA1.mat')); dzBA1 = Lb.dzBA1; FBA1 = Lb.FBA1; tr = dzBA1.trace; nE = numel(L0.endurance);
fo = fopen(fullfile(OUTD, 'MRSolve_cooling_AB_r1.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fo, varargin{:})];
say('MR003 radiator A / B1 / B2 r1 re-score (runs/_dev/mhb/rad/rad_AB_r1.m, %s). Model as r0 (e059). Bodywork basis: agent r1 totals MINUS the seat shell 2.55 kg (in the seat row) at the brep shell CG (863, 0, 326); Al / SS panels INCLUDED; + LV tray 0.33 kg.\n', char(datetime('now')));
cdA = aeroCoolingDefaults(struct('core', struct('W', 0.33, 'H', 0.35, 'Fd', 0.032))); cdB = aeroCoolingDefaults(struct('core', struct('W', 0.305, 'H', 0.23, 'Fd', 0.051, 'Fp', 25.4e-3 / 16)));
Vall = []; for k = 1:nE, Vall = [Vall; L0.endurance{k}.V(:)]; end, Vt = linspace(max(min(Vall), 1), max(Vall), 16)'; %#ok<AGROW>
rho = 101325 / (287.05 * 318.15); q20 = 0.5 * rho * 400; AcA = 0.33 * 0.35; AcB = 0.305 * 0.23;
% (1) A exit sweep
exA = [0.0520 0.0540 0.0560 0.0580 0.0600 0.0640]; QA = zeros(size(exA)); say('\n(1) Config A exit sweep (inlet 0.0693 m2 per pod, series):\nexit_m2,exit_over_face,Qavg_course9_kW,Qmin_kW,Qavg_11courses_min_kW,CdA_cooling_m2,meets_25kW\n');
for k = 1:numel(exA)
    c_ = cdA; c_.Ain_m2 = 0.0693; c_.Aex_m2 = exA(k); o = radCool(c_, 2, true, Vt, false); [Q9, Qm] = radLapAvg(Vt, o.Q, tr.t, tr.V); Qc = zeros(nE, 1); for e = 1:nE, Qc(e) = radLapAvg(Vt, o.Q, L0.endurance{e}.t, L0.endurance{e}.V); end
    o20 = radCool(c_, 2, true, 20, false); QA(k) = Q9 / 1e3; say('%.4f,%.3f,%.2f,%.2f,%.2f,%.4f,%d\n', exA(k), exA(k) / AcA, Q9 / 1e3, Qm / 1e3, min(Qc) / 1e3, o20.D / q20, Q9 >= 25e3);
end
iP = find(QA >= 25, 1); if QA(exA == 0.0560) >= 25, exS = 0.0560; elseif ~isempty(iP), exS = exA(iP); else, exS = exA(end); end
say('A: Q_avg at 0.0560 = %.2f kW (%s); smallest passing exit in the sweep: %s -> A scored at exit %.4f m2\n', QA(exA == 0.0560), char(string(QA(exA == 0.0560) >= 25)), mat2str(exA(iP)), exS);
% (2)(3) configs
seatM = 2.55; seatC = [863 0 326]; tray = {'LV tray + isolators [S radiator agent r1]', 0.33, 1078, -413, 83};
bodyRow = @(m, c) deal(m - seatM, (m * c - seatM * seatC) / (m - seatM));
CF = struct('name', {'A', 'B1', 'B2'}, 'cd', {cdA, cdB, cdB}, 'n', {2, 1, 2}, 'series', {true, false, true}, 'Ain', {0.0693, 0.0561, 0.0561}, 'Aex', {exS, 0.6 * AcB, 0.6 * AcB}, ...
    'podA', {[0.150 0.150], [0.125 0.110], [0.125 0.125]}, 'inlet', {[1 1], [1 0], [1 1]}, 'rad', {[12.41 742 112 214], [7.42 692 411 216], [14.74 692 3 212]}, 'body', {[15.01 689 -4 231], [14.06 690 11 229], [14.60 688 -4 230]});
say('\n(2) scored configs:\nconfig,inlet_m2,exit_m2,Qavg_course9_kW,margin_kW,CdA_cooling,CdA_pods,total_mass_kg,radiator_row_kg,bodywork_row_kg,CG_X,CG_Z,front_share,static_ClA,static_CdA,static_CoP,capped,uncapped,FSG,t_accel,t_skid,t_AX,t_endu_lap\n');
SC = struct([]);
for j = 1:numel(CF)
    f = CF(j); c_ = f.cd; c_.Ain_m2 = f.Ain; c_.Aex_m2 = f.Aex; o = radCool(c_, f.n, f.series, Vt, false); Q9 = radLapAvg(Vt, o.Q, tr.t, tr.V) / 1e3; o20 = radCool(c_, f.n, f.series, 20, false); CdAc = o20.D / q20;
    CdApods = 0.20 * sum(max(f.podA - f.Ain * f.inlet, 0)) * 1.05;
    [cj, rj] = radBuild(car0, info0, tr, FBA1, f, c_, CdAc);
    [mb, cb] = bodyRow(f.body(1), f.body(2:4)); mc = cj.mass.components; nm = {mc.name}; kR = find(strncmp(nm, 'Radiator', 8)); kB = find(strncmp(nm, 'Undertray', 9));
    mc(kR).mass_kg = f.rad(1); mc(kR).x_mm = f.rad(2); mc(kR).y_mm = f.rad(3); mc(kR).z_mm = f.rad(4); mc(kB).mass_kg = mb; mc(kB).x_mm = cb(1); mc(kB).y_mm = cb(2); mc(kB).z_mm = cb(3);
    mc(end + 1) = mc(kR); mc(end).name = tray{1}; mc(end).mass_kg = tray{2}; mc(end).x_mm = tray{3}; mc(end).y_mm = tray{4}; mc(end).z_mm = tray{5}; cj.mass.components = mc; %#ok<SAGROW>
    S = fsScoreCar(cj, ctx, 'qss'); m = [mc.mass_kg]; M_ = sum(m); X_ = m * [mc.x_mm]' / M_; Z_ = m * [mc.z_mm]' / M_;
    say('%s,%.4f,%.4f,%.2f,%+.2f,%.4f,%.4f,%.2f,%.2f,%.2f,%.1f,%.1f,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.4f,%s\n', f.name, f.Ain, f.Aex, Q9, Q9 - 25, CdAc, CdApods, M_, f.rad(1), mb, X_, Z_, 1 - X_ / (1000 * cj.geometry.wheelbase_m), rj.static, ...
        S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, strjoin(arrayfun(@(x) sprintf('%.3f', x), S.times(:)', 'UniformOutput', false), ','));
    SC(end + 1).name = f.name; SC(end).S = S; SC(end).c = cj; SC(end).CdAc = CdAc; SC(end).f = f; SC(end).cd = c_; SC(end).Q9 = Q9; SC(end).P = rj.P; %#ok<SAGROW>
end
say('basis: bodywork row = agent total - seat shell 2.55 (seat row) at the brep shell CG (863, 0, 326); Al / SS panels (A 3.53, B1 3.35, B2 3.53) kept in. If the BA1 12.85 row excluded them, add %.2f x 3.5 kg points back (e059 slope, uncapped).\n', 1.251);
% (4) item 6 r1
L6 = load(fullfile(RD, 'mass_r6p3e.mat')); cM = L6.cM; SM = L6.SM; A_ = SC(1);
mc = cM.mass.components; nm = {mc.name}; kR = find(strncmp(nm, 'Radiator', 8)); kB = find(strncmp(nm, 'Undertray', 9)); [mb, cb] = bodyRow(15.01, [689 -4 231]);
mc(kR).mass_kg = 12.41; mc(kR).x_mm = 742; mc(kR).y_mm = 112; mc(kR).z_mm = 214; mc(kB).mass_kg = mb; mc(kB).x_mm = cb(1); mc(kB).y_mm = cb(2); mc(kB).z_mm = cb(3);
mc(end + 1) = mc(kR); mc(end).name = tray{1}; mc(end).mass_kg = tray{2}; mc(end).x_mm = tray{3}; mc(end).y_mm = tray{4}; mc(end).z_mm = tray{5};
cM1 = A_.c; cM1.mass.components = mc; S1 = fsScoreCar(cM1, ctx, 'qss'); m = [mc.mass_kg]; M_ = sum(m); X_ = m * [mc.x_mm]' / M_; Z_ = m * [mc.z_mm]' / M_; Y_ = m * arrayfun(@(q) getfield_or(q, 'y_mm', 0), mc)' / M_;
pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
say('\n(4) ITEM 6 r1 car (item-6 rows + A r1 radiator 12.41 + bodywork r1 %.2f kg @ %s + LV tray 0.33; A cooling drag at exit %.4f): %.2f kg, CG X %.1f Y %.1f Z %.1f, front share %.4f\n    capped %.3f uncapped %.4f FSG %.4f | times %s | vs item-6 r0 (e087) %s\n', ...
    mb, mat2str(round(cb, 1)), exS, M_, X_, Y_, Z_, 1 - X_ / (1000 * cM1.geometry.wheelbase_m), pts(S1), mat2str(round(S1.times(:)', 3)), mat2str(pts(S1) - pts(SM), 4));
cM = cM1; SM = S1; save(fullfile(RD, 'mass_r6p3e_r1.mat'), 'cM', 'SM', 'SC', 'exS'); fclose(fo); fprintf('wrote %s\n', fullfile(OUTD, 'MRSolve_cooling_AB_r1.txt'));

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
for s = 1:2, bp.pods(s).A_front_m2 = f.podA(s); bp.pods(s).A_inlet_m2 = cd.Ain_m2 * f.inlet(s); end
B = aeroBodyDrag(c, bp); P.body = struct('CdA', B.CdA + CdAcool, 'z_m', (B.CdA * B.z_m + CdAcool * 0.22) / (B.CdA + CdAcool));
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', info0.hFW0, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', info0.hFW0, 'BA0');
m = c.aero.maps.full; iF = find(m.hF_mm == 35); iR = find(m.hR_mm == 45); rec.static = [m.ClA(iF, iR) m.CdA(iF, iR) m.CoP(iF, iR)]; rec.P = P; rec.B = B;
end
