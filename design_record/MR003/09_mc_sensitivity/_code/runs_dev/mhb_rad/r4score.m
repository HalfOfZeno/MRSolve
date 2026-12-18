% r4score.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad) - FW r4 candidates (aero agent map r4) as PARTS blocks on car (d1) = (d) + RH1 (front springs x1.5, front +10,
% 4-corner packers clearance-only) + FW h 65 (true static 80.4). P = r3 parts (P3: BA1 floor / body / cooling kept) with P.fw replaced by r4 parts.fw.L / M / H /
% M-noskirt; RW = r3 M (as P3) except the 'RW H' row (parts.rw.H). FW r4 mass +0.6 kg on the 'Front wing' row (agent: "about +0.6 kg", exact number not in the map
% folder) - scored with and without it for fw.M. Then the r4 family route (aeroMapFamily + aeroMapSelect, rev B constants, NOT BA1 - labelled) if it runs.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Ld = load(fullfile(RD, 'mass_r6p3e_r3.mat')); cD = Ld.cM; P3 = Ld.P3; L1 = load(fullfile(RD, 'mass_r6p3e_r3_d1.mat')); S1 = L1.SM;
AZ = fullfile(R0_, 'runs', '_dev', 'aero_r4'); J = jsondecode(fileread(fullfile(AZ, 'r4', 'r4_summary.json'))); JN = jsondecode(fileread(fullfile(AZ, 'r4', 'r4_parts_FW_M_noskirt.json')));
fid = fopen(fullfile(RD, 'r4score.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
stat = @(m) [m.ClA(m.hF_mm == 35, m.hR_mm == 45) m.CdA(m.hF_mm == 35, m.hR_mm == 45) m.CoP(m.hF_mm == 35, m.hR_mm == 45)];
cR = cD; cR.setup.springRateFront_Npmm = cR.setup.springRateFront_Npmm * 1.5; h = 65;
setp = @(P, blk) cpy(P, blk);
jw = find(strncmp({cR.mass.components.name}, 'Front wing', 10), 1); cRm = cR; cRm.mass.components(jw).mass_kg = cRm.mass.components(jw).mass_kg + 0.6;
V = {'r3 parts (car d1 as saved)', P3, cR; 'r4 fw.M, RW r3 M, +0.6 kg', cpy(P3, 'fw', J.parts.fw.M), cRm; 'r4 fw.M, RW r3 M, mass as r3', cpy(P3, 'fw', J.parts.fw.M), cR; ...
     'r4 fw.L, RW r3 M, +0.6 kg', cpy(P3, 'fw', J.parts.fw.L), cRm; 'r4 fw.H, RW r3 M, +0.6 kg', cpy(P3, 'fw', J.parts.fw.H), cRm; 'r4 fw.M noskirt, RW r3 M, +0.6 kg', cpy(P3, 'fw', JN.fw_M_noskirt), cRm};
if isfield(J.parts.rw, 'H'), V(end + 1, :) = {'r4 fw.M + RW H, +0.6 kg', cpy(cpy(P3, 'fw', J.parts.fw.M), 'rw', J.parts.rw.H), cRm}; end
say('car (d1) saved: %s | FW h %g, front +10, RW = r3 parts.rw.M unless stated\nvariant | static ClA CdA CoP (map 35/45, before the +10 shift) | capped uncapped FSG | vs car (d1) | times accel skid AX endu-lap\n', mat2str(round(pts(S1), 3)), h);
for k = 1:size(V, 1)
    c = shift(setMaps(V{k, 3}, info0, V{k, 2}, h), 10); S = fsScoreCar(c, ctx, 'qss'); s = stat(setMaps(V{k, 3}, info0, V{k, 2}, h).aero.maps.full);
    say('%s | %s | %s | %s | %s\n', V{k, 1}, mat2str(round(s, 4)), mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(S1), 3)), mat2str(round(S.times(:)', 3)));
end
try
    fam = aeroMapFamily(fullfile(AZ, 'r4', 'aero_map_MR003_r4_index.csv')); cF = cRm;
    for cf = {'full', 'front', 'wings'}, try, cF.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, h, 'M', 'M'); catch e_, say('family select %s: %s\n', cf{1}, e_.message); end, end
    cF = shift(cF, 10); SF = fsScoreCar(cF, ctx, 'qss'); say('r4 FAMILY route (aeroMapSelect h %g M|M; undertray / body = rev B constants, NOT BA1): static %s | %s | vs car (d1) %s\n', h, mat2str(round(stat(cF.aero.maps.full), 4)), mat2str(round(pts(SF), 3)), mat2str(round(pts(SF) - pts(S1), 3)));
catch e_, say('r4 family route failed: %s\n', e_.message); end
fclose(fid);

function P = cpy(P, w, blk)
for f = fieldnames(blk)', v = blk.(f{1}); if isnumeric(v), v = v(:)'; end; P.(w).(f{1}) = v; end
end
function c = setMaps(c, info0, P, h)
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', h, 'BA0');
end
function c = shift(c, dF)
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - dF; c.aero.maps.(mf{i}) = m; end, end
end
