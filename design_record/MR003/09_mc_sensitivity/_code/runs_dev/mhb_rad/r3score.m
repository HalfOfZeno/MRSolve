% r3score.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad) - (c) aero map r3 re-score and (d) RH1 recommendation re-run, on car (c) = mass_r6p3e_r2lowCG.mat (lead baseline).
% r3 enters two ways: (1) PARTS: the r3 wing parts (r3_summary.json 'parts', fw M / rw M) replace the rev B wing parts inside the car's BA1 body-aero parts set
% (BA1 floor / body / cooling kept) -> aeroMapParts -> like-for-like delta r3 vs rev B wings on car (c); (2) FAMILY: aeroMapFamily(r3 index) + aeroMapSelect(fam, cfg, 90, 'M', 'M')
% replacing the car's maps (undertray / body = rev B constants, NOT BA1 - labelled). (d) RH1 on car (c) + r3 parts: front spring x1.5, front static ride +10 (maps read at
% hF + 10), FW 50 mm (packer at 25 mm is a clearance-model item only, not in qss); then FW ClA x1.35 and the scale to CoP 0.45 at 50 mm.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(RD, 'mass_r6p3e_r2lowCG.mat')); cC = Lb.cM; SC0 = Lb.SM; P0 = getfield(load(fullfile(RD, 'mass_r6p3e_r1.mat'), 'SC'), 'SC'); P0 = P0(1).P;
AZ = fullfile(R0_, 'runs', '_dev', 'aero_r3'); if ~isfolder(AZ), mkdir(AZ); end; unzip('C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\aero_map_MR003_r3.zip', AZ);
fid = fopen(fullfile(RD, 'r3score.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
stat = @(m) [m.ClA(m.hF_mm == 35, m.hR_mm == 45) m.CdA(m.hF_mm == 35, m.hR_mm == 45) m.CoP(m.hF_mm == 35, m.hR_mm == 45)];
J = jsondecode(fileread(fullfile(AZ, 'r3', 'r3_summary.json'))); P3 = P0;
for f = fieldnames(J.parts.fw.M)', P3.fw.(f{1}) = J.parts.fw.M.(f{1})(:)'; end; for f = fieldnames(J.parts.rw.M)', P3.rw.(f{1}) = J.parts.rw.M.(f{1})(:)'; end
say('car (c) baseline (rev B wing parts in BA1): static %s | %s | times %s\n', mat2str(round(stat(cC.aero.maps.full), 4)), mat2str(round(pts(SC0), 3)), mat2str(round(SC0.times(:)', 3)));
mk = @(c, P, h) setMaps(c, info0, P, h);
c3 = mk(cC, P3, info0.hFW0); S3 = fsScoreCar(c3, ctx, 'qss');
say('(1) r3 PARTS in BA1, FW %g: static %s | %s | delta vs rev B parts %s | times %s\n', info0.hFW0, mat2str(round(stat(c3.aero.maps.full), 4)), mat2str(round(pts(S3), 3)), mat2str(round(pts(S3) - pts(SC0), 3)), mat2str(round(S3.times(:)', 3)));
try
    fam = aeroMapFamily(fullfile(AZ, 'r3', 'aero_map_MR003_r3_index.csv')); cF = cC; for cf = {'full', 'front', 'wings'}, try, cF.aero.maps.(cf{1}) = aeroMapSelect(fam, cf{1}, 90, 'M', 'M'); catch e_, say('select %s: %s\n', cf{1}, e_.message); end, end
    SF = fsScoreCar(cF, ctx, 'qss'); say('(2) r3 FAMILY (rev B undertray / body constants, NOT BA1): static %s | %s | vs car (c) %s\n', mat2str(round(stat(cF.aero.maps.full), 4)), mat2str(round(pts(SF), 3)), mat2str(round(pts(SF) - pts(SC0), 3)));
catch e_, say('(2) family route failed: %s\n', e_.message); end
% (d) RH1 on car (c) + r3 parts
cR = cC; cR.setup.springRateFront_Npmm = cR.setup.springRateFront_Npmm * 1.5;
for h = [info0.hFW0 50]
    c = shift(mk(cR, P3, h), 10); S = fsScoreCar(c, ctx, 'qss');
    say('(d) RH1 (front spring x1.5, front +10) + r3, FW %g: static(map at 35/45) %s | %s | vs car (c) %s | times %s\n', h, mat2str(round(stat(mk(cR, P3, h).aero.maps.full), 4)), mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(SC0), 3)), mat2str(round(S.times(:)', 3)));
end
P = P3; P.fw.ClA = P.fw.ClA * 1.35; P.fw.CdAp = P.fw.CdAp * 1.35; P.fw.CdAi = P.fw.CdAi * 1.35^2; c = shift(mk(cR, P, 50), 10); S = fsScoreCar(c, ctx, 'qss'); s = stat(mk(cR, P, 50).aero.maps.full);
say('(d) RH1 + r3 + FW ClA x1.35, FW 50: static ClA %.4f CdA %.4f CoP %.4f | %s | vs car (c) %s | times %s\n', s, mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(SC0), 3)), mat2str(round(S.times(:)', 3)));
fF = @(k) stat(mk(cR, scl(P3, k), 50).aero.maps.full) * [0; 0; 1] - 0.45; try, kF = fzero(fF, [0.8 2.5]); catch, kF = NaN; end
if isfinite(kF), c = shift(mk(cR, scl(P3, kF), 50), 10); S = fsScoreCar(c, ctx, 'qss'); s = stat(mk(cR, scl(P3, kF), 50).aero.maps.full);
    say('(d) RH1 + r3 + FW ClA x%.3f (CoP 0.45), FW 50: static ClA %.4f CdA %.4f CoP %.4f | %s | vs car (c) %s | times %s\n', kF, s, mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(SC0), 3)), mat2str(round(S.times(:)', 3))); end
fclose(fid);

function c = setMaps(c, info0, P, h)
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', h, 'BA0');
end
function c = shift(c, dF)
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - dF; c.aero.maps.(mf{i}) = m; end, end
end
function P = scl(P, k)
P.fw.ClA = P.fw.ClA * k; P.fw.CdAp = P.fw.CdAp * k; P.fw.CdAi = P.fw.CdAi * k^2;
end
