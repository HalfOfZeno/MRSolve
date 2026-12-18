% mass_r3.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad) - car (d) = car (b) mass_r6p3e_r2.mat + systems r3 rows (MR003_systems_r3.md section 6) + r3 wing parts.
% NOT scored (lead): the r2 low-CG air-tank / fuse-box moves (car (c)) - they FAILED packaging. The harness trunk move (Z 382 -> 320) is inside LV r3.
% ECU 0.88 / BSPD 0.15 / tray 0.30 / isolators 0.03 = bodywork r1 'lv' group 1.36 kg @ (1078, -420, 83) (b1/out/rows.json). In car (b) the ECU + BSPD sat in
% LV r2 (4.025) and only tray + isolators 0.33 had a row; LV r3 2.771 excludes them -> the tray row becomes the full bodywork lv group (ECU once).
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(RD, 'mass_r6p3e_r2.mat')); cB = Lb.cM; SB = Lb.SM; Lc2 = load(fullfile(RD, 'mass_r6p3e_r2lowCG.mat')); SC0 = Lc2.SM;
P0 = getfield(load(fullfile(RD, 'mass_r6p3e_r1.mat'), 'SC'), 'SC'); P0 = P0(1).P;
AZ = fullfile(R0_, 'runs', '_dev', 'aero_r3'); J = jsondecode(fileread(fullfile(AZ, 'r3', 'r3_summary.json'))); P3 = P0;
for f = fieldnames(J.parts.fw.M)', P3.fw.(f{1}) = J.parts.fw.M.(f{1})(:)'; end; for f = fieldnames(J.parts.rw.M)', P3.rw.(f{1}) = J.parts.rw.M.(f{1})(:)'; end
fid = fopen(fullfile(RD, 'mass_r3.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
stat = @(m) [m.ClA(m.hF_mm == 35, m.hR_mm == 45) m.CdA(m.hF_mm == 35, m.hR_mm == 45) m.CoP(m.hF_mm == 35, m.hR_mm == 45)];
nmr = @(mc, s) find(strncmp({mc.name}, s, numel(s)), 1);
mb = cB.mass.components; old = mb;
jl = nmr(mb, 'Electrics'); mb(jl).mass_kg = 2.771; mb(jl).x_mm = 924.7; mb(jl).y_mm = -149.1; mb(jl).z_mm = 507.3; mb(jl).name = 'Electrics: LV electrical r3 (no ECU / BSPD) [S systems r3]';
jh = nmr(mb, 'Harness mounts'); mb(jh).mass_kg = 0.479; mb(jh).x_mm = 890.4; mb(jh).y_mm = 0; mb(jh).z_mm = 248.5; mb(jh).name = 'Harness mounts [S systems r3]';
jq = nmr(mb, 'Fluids'); mb(jq).mass_kg = 1.791; mb(jq).x_mm = 1241.9; mb(jq).y_mm = 132.1; mb(jq).z_mm = 395.5; mb(jq).name = 'Fluids + coolant header (swirl pot) [S systems r3]';
jf = nmr(mb, 'Fuel + tank'); mb = setGroup(mb, jf, [2.669 964.1 75.3 167.9; 4.202 929.9 58.2 126.8]);
js = nmr(mb, 'Pneumatic shifter'); mb(js).mass_kg = 1.948; mb(js).x_mm = 1315.7; mb(js).y_mm = 89.8; mb(js).z_mm = 559.5; mb(js).name = 'Pneumatic shifter [S systems r3]';
jr = nmr(mb, 'Radiator'); mb = setGroup(mb, jr, [mb(jr).mass_kg mb(jr).x_mm mb(jr).y_mm mb(jr).z_mm; -0.11 1175 220 460]);
jt = nmr(mb, 'LV tray'); mb(jt).mass_kg = 1.36; mb(jt).x_mm = 1078; mb(jt).y_mm = -420; mb(jt).z_mm = 83; mb(jt).name = 'LV tray + isolators + ECU 0.88 + BSPD 0.15 [bodywork r1 lv group]';
say('car (d) row changes vs car (b) (kg @ X, Y, Z mm):\n');
for j = [jl jh jq jf js jr jt], say('  %-62s %7.3f @ (%6.1f, %6.1f, %5.1f) -> %7.3f @ (%6.1f, %6.1f, %5.1f)\n', old(j).name, old(j).mass_kg, old(j).x_mm, old(j).y_mm, old(j).z_mm, mb(j).mass_kg, mb(j).x_mm, mb(j).y_mm, mb(j).z_mm); end
say('  ECU check: rows containing ECU/BSPD text: %s\n', strjoin({mb(contains({mb.name}, {'ECU', 'BSPD'})).name}, ' | '));
cD = cB; cD.mass.components = mb; mk = @(c, P, h) setMaps(c, info0, P, h);
cD3 = mk(cD, P3, info0.hFW0); cB3 = mk(cB, P3, info0.hFW0);
V = {'(b) mass_r6p3e_r2 (rev B wing parts)', cB, SB; '(b) + r3 wing parts', cB3, []; '(d) (b) + systems r3 rows, rev B wing parts', cD, []; '(d) + r3 wing parts [mass_r6p3e_r3]', cD3, []};
say('variant,mass_kg,CG_X,CG_Y,CG_Z,front_share,static ClA/CdA/CoP,capped,uncapped,FSG,t_accel,t_skid,t_AX,t_endu_lap\n');
for k = 1:size(V, 1)
    c = V{k, 2}; if isempty(V{k, 3}), V{k, 3} = fsScoreCar(c, ctx, 'qss'); end; S = V{k, 3}; m = [c.mass.components.mass_kg]; M_ = sum(m); X_ = m * [c.mass.components.x_mm]' / M_; Z_ = m * [c.mass.components.z_mm]' / M_; Y_ = m * [c.mass.components.y_mm]' / M_;
    say('%s,%.2f,%.1f,%.1f,%.1f,%.4f,%s,%.3f,%.4f,%.4f,%s\n', V{k, 1}, M_, X_, Y_, Z_, 1 - X_ / (1000 * c.geometry.wheelbase_m), mat2str(round(stat(c.aero.maps.full), 4)), pts(S), strjoin(arrayfun(@(x) sprintf('%.3f', x), S.times(:)', 'UniformOutput', false), ','));
end
d = @(a, b) pts(V{a, 3}) - pts(V{b, 3});
say('\ndeltas (capped / uncapped / FSG): r3 rows alone (d)-(b) %s | r3 wings on (b) %s | r3 wings on (d) %s | (d)+r3 - (b) %s | (d)+r3 - car (c) %s\n', mat2str(d(3, 1), 4), mat2str(d(2, 1), 4), mat2str(d(4, 3), 4), mat2str(d(4, 1), 4), mat2str(round(pts(V{4, 3}) - pts(SC0), 4)));
cM = cD3; SM = V{4, 3}; cDrevB = cD; SDrevB = V{3, 3}; save(fullfile(RD, 'mass_r6p3e_r3.mat'), 'cM', 'SM', 'cDrevB', 'SDrevB', 'P3'); fclose(fid);

function mc = setGroup(mc, j, G)
m = sum(G(:, 1)); mc(j).mass_kg = m; mc(j).x_mm = G(:, 1)' * G(:, 2) / m; mc(j).y_mm = G(:, 1)' * G(:, 3) / m; mc(j).z_mm = G(:, 1)' * G(:, 4) / m;
end
function c = setMaps(c, info0, P, h)
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', h, 'BA0');
end
