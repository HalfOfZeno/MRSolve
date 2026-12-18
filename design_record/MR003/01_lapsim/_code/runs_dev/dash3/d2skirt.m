% d2skirt.m (22 Nov 2026, SHADOW runs/_dev/dash3) - coordinator 22 Nov: FW r4 endplate / footplate bottom raised +8 mm (CAD Z 57.0 -> 46.6, X -941 -> -344)
% after the e133 table gave the skirt LE -0.2 mm dynamic on (d2) loads. Skirt-raise ClA loss bounded [A]: hi = fw.L as mapped (skirt at the old line),
% lo = fw.L x the fw.M noskirt / skirt ratios (FW ClA 2.578 / 2.690, FW CdA 0.878 / 0.928); car (d2) := the MIDPOINT car (factors halfway), scored.
% Files: old (d2) -> mass_r6p3e_r3_d2skirt.mat (+ its MC mc_mr003_d2skirt.*), lo -> mass_r6p3e_r3_d2noskirt.mat, new (d2) -> mass_r6p3e_r3_d2.mat.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); DD = fullfile(R0_, 'runs', '_dev', 'dash3');
addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
L1 = load(fullfile(RD, 'mass_r6p3e_r3_d1.mat')); S1 = L1.SM; Ld = load(fullfile(RD, 'mass_r6p3e_r3.mat')); cD = Ld.cM; P3 = Ld.P3;
if ~isfile(fullfile(RD, 'mass_r6p3e_r3_d2skirt.mat')), copyfile(fullfile(RD, 'mass_r6p3e_r3_d2.mat'), fullfile(RD, 'mass_r6p3e_r3_d2skirt.mat')); end
for ex = {'.mat', '.txt'}, f = fullfile(RD, ['mc_mr003_d2' ex{1}]); if isfile(f) && ~isfile(fullfile(RD, ['mc_mr003_d2skirt' ex{1}])), movefile(f, fullfile(RD, ['mc_mr003_d2skirt' ex{1}])); end, end
Lh = load(fullfile(RD, 'mass_r6p3e_r3_d2skirt.mat')); cH = Lh.cM; SH = Lh.SM; P4 = Lh.P4;
pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total]; stat = @(m) [m.ClA(m.hF_mm == 35, m.hR_mm == 45) m.CdA(m.hF_mm == 35, m.hR_mm == 45) m.CoP(m.hF_mm == 35, m.hR_mm == 45)];
rCl = 2.578 / 2.690; rCd = 0.878 / 0.928; fid = fopen(fullfile(RD, 'd2skirt.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
say('skirt bound factors [A]: FW ClA x %.4f, FW CdA x %.4f (lo); midpoint x %.4f / x %.4f\n', rCl, rCd, (1 + rCl) / 2, (1 + rCd) / 2);
R = struct('name', {}, 'S', {}, 'c', {}, 'P', {}, 's', {});
for q = 1:2
    if q == 1, kc = rCl; kd = rCd; nm = 'd2noskirt'; else, kc = (1 + rCl) / 2; kd = (1 + rCd) / 2; nm = 'd2'; end
    P = P4; P.fw.ClA = P.fw.ClA * kc; for g = {'CdAp', 'CdAi'}, if isfield(P.fw, g{1}), P.fw.(g{1}) = P.fw.(g{1}) * kd; end, end
    c = cH; c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', 65, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', 65, 'BA0'); s0 = stat(c.aero.maps.full); c = shift(c, 10);
    t0 = tic; S = fsScoreCar(c, ctx, 'qss'); R(q) = struct('name', nm, 'S', S, 'c', c, 'P', P, 's', s0);
    say('%-10s static ClA CdA CoP %s | %s | vs skirt car %s (%.0f s)\n', nm, mat2str(round(s0, 4)), mat2str(round(pts(S), 3)), mat2str(round(pts(S) - pts(SH), 3)), toc(t0));
    cM = c; SM = S; P4 = P; note = sprintf('car %s: (d1) + FW r4 hole L with the skirt-raise loss factors ClA x %.4f CdA x %.4f [A], %s', nm, kc, kd, char(datetime('now')));
    save(fullfile(RD, ['mass_r6p3e_r3_' nm '.mat']), 'cM', 'SM', 'P4', 'note'); P4 = Lh.P4;
end
say('car (d1) %s | d2 hi (skirt, old line) %s | d2 MID (= car d2) %s | d2 lo (no skirt) %s\n', mat2str(round(pts(S1), 3)), mat2str(round(pts(SH), 3)), mat2str(round(pts(R(2).S), 3)), mat2str(round(pts(R(1).S), 3)));
say('times d2 mid %s | per event capped %s\n', mat2str(round(R(2).S.times(:)', 3)), mat2str(round(R(2).S.pointsCapped.perEvent(:)', 3)));
% ---- clearance (same model as d2score.m), skirt +8, front-load increment of the MID car over (d1)
E = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e'); LC = E.cases(strcmp({E.cases.kind}, 'ggv')); sFz = E.cases(1).staticFz;
cDd = carDerive(cD); kw = [cDd.derived.wheelRateFront_Npmm cDd.derived.wheelRateRear_Npmm]; kt = 135; L = 1000 * cD.geometry.wheelbase_m;
comp = @(dFz, k, s) min(max(dFz, 0) / k, s) + max(0, max(dFz, 0) - k * s) / (5 * k) + min(dFz, 0) / k + dFz / kt;
s1 = stat(setMaps(cD, info0, P3, 65).aero.maps.full); rho = 1.18; Pk = 67.9e3; dF = 10; dR = 0;
for q = [2 1]
    s2 = R(q).s; dClAF = s2(1) * s2(3) - s1(1) * s1(3); dClAR = s2(1) * (1 - s2(3)) - s1(1) * (1 - s1(3)); vTop = (0.9 * Pk / (0.5 * rho * s2(2)))^(1/3);
    dFzF = 0.5 * rho * vTop^2 * dClAF / 2; dFzR = 0.5 * rho * vTop^2 * dClAR / 2; Dd = zeros(numel(LC), 4);
    for i = 1:numel(LC), c_ = LC(i); Dd(i, :) = [comp(c_.corners.FL(3) - sFz(1) + dFzF, kw(1) * 1.5, 25), comp(c_.corners.FR(3) - sFz(2) + dFzF, kw(1) * 1.5, 25), comp(c_.corners.RL(3) - sFz(3) + dFzR, kw(2), 25), comp(c_.corners.RR(3) - sFz(4) + dFzR, kw(2), 25)]; end
    dropF = @(x) max(max(Dd(:, 1) + (Dd(:, 3) - Dd(:, 1)) * x / L, Dd(:, 2) + (Dd(:, 4) - Dd(:, 2)) * x / L)); raise = @(x) dF + (dR - dF) * x / L;
    PT = struct('n', {'FW r4 main low point (|Y|<223.5)', 'FW skirt LE (X -941) +8', 'FW skirt mid (X -642.5) +8', 'FW skirt TE (X -344) +8', 'floor front', 'skid blocks', 'floor rear fences', 'frame DLa-DLb', 'sump plate'}, ...
        'x', {-831.7, -941, -642.5, -344, -101.5, 400, 1400, 1500, 1316}, 'z', {65, 57.0, 51.8, 46.6, 34.3, 32, 44.0, 52.8, 70.5});
    say('\n%s loads: dClA front %+.3f rear %+.3f m2 over (d1), vTop %.1f m/s, added per-wheel front %+.0f N rear %+.0f N (every ggv case, conservative)\npoint | X | CAD Z | true static Z | dynamic min\n', R(q).name, dClAF, dClAR, vTop, dFzF, dFzR);
    for k = 1:numel(PT), p = PT(k); ts = p.z + raise(p.x); say('%s | %.1f | %.1f | %.1f | %.1f\n', p.n, p.x, p.z, ts, ts - dropF(p.x)); end
end
fclose(fid); clear R; disp('d2skirt DONE');
function c = setMaps(c, info0, P, h)
c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', h, 'BA0');
end
function c = shift(c, dF)
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - dF; c.aero.maps.(mf{i}) = m; end, end
end
