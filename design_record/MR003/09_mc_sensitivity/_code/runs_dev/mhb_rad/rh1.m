% rh1.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad; coordinator RH1 + FW at RH1) - ride height / springing with the T 2.2.1 DYNAMIC clearance as a hard row.
% Car (b) = mass_r6p3e_r2.mat. Clearance points (static Z, X): FW lowest = hFW0 at X -839 [S rev B]; floor front 34.3 @ -101.5 [S bodywork r0]; skid blocks 32 @ X 400 [A position];
% floor rear fences 44.0 @ 1400 [S]; lowest frame (DLa-DLb) 52.8 @ 1500 [S rules audit]; sump plate 70.5 @ 1316 [S]; exhaust NOT modelled (no lowest-point data) [flag].
% Drops per ggv case and side from the corner-load change: spring (wheel rate x mult, packer at wheel travel s_max then 5 x rate [A]) in series with the tyre 135 N/mm;
% decomposition heave / pitch / roll printed for the worst case; points move rigidly with the chassis (linear in X between the axles). Static ride raise dF / dR.
% Aero at dynamic ride heights: the corner loads are the lap-sim peaks (aero included at the sim's ride heights) - not re-iterated here [flag].
% Scoring: ride raise = aero maps read at hF + dF / hR + dR (map axes shifted); spring rates scaled if a spring-rate field is found in the car (printed), else ride-height only.
% Then at the RH1 pick: legal FW static heights, FW heights 50 / 60 if legal, and the FW ClA scale to CoP 0.45 (not 0.53) at the best legal FW height.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; W_ = fullfile(R0_, 'runs', '_dev', 'body', 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(RD, 'mass_r6p3e_r2.mat')); cB = Lb.cM; SB = Lb.SM; P0 = getfield(load(fullfile(RD, 'mass_r6p3e_r1.mat'), 'SC'), 'SC'); P0 = P0(1).P;
E = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e'); LC = E.cases(strcmp({E.cases.kind}, 'ggv')); sFz = E.cases(1).staticFz;
fid = fopen(fullfile(RD, 'rh1.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})]; pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
cD = carDerive(cB); kw = [cD.derived.wheelRateFront_Npmm cD.derived.wheelRateRear_Npmm]; kt = 135; L = 1000 * cB.geometry.wheelbase_m;
sp = findFields(cB, '(?i)spring.*rate|k_?spring|springRate'); say('car (b): %s | wheel rate F %.1f R %.1f N/mm | spring-rate fields found: %s\n', mat2str(round(pts(SB), 3)), kw, strjoin(sp, ', '));
PT = struct('n', {'FW lowest (hFW0)', 'floor front', 'skid blocks [A X]', 'floor rear fences', 'frame DLa-DLb', 'sump plate'}, 'x', {-839, -101.5, 400, 1400, 1500, 1316}, 'z', {info0.hFW0, 34.3, 32, 44.0, 52.8, 70.5});
% corner compressions per case (mm, + = down) for given rates
comp = @(dF, k, s) min(max(dF, 0) / k, s) + max(0, max(dF, 0) - k * s) / (5 * k) + min(dF, 0) / k + dF / kt;
MF = [1 1.25 1.5 2 2.5]; MR = [1 1.25 1.5 2]; DF = [0 5 10]; DR = [0 5 10]; SM = [inf 35 25]; G = [];
for mf = MF, for mr = MR, for sm = SM
    wd = -inf(1, numel(PT)); wc = cell(1, numel(PT));
    for i = 1:numel(LC)
        c = LC(i); d = [comp(c.corners.FL(3) - sFz(1), kw(1) * mf, sm), comp(c.corners.FR(3) - sFz(2), kw(1) * mf, sm), comp(c.corners.RL(3) - sFz(3), kw(2) * mr, sm), comp(c.corners.RR(3) - sFz(4), kw(2) * mr, sm)];
        for sd = 1:2, f = d(sd); r = d(sd + 2); for q = 1:numel(PT), dd = f + (r - f) * PT(q).x / L; if dd > wd(q), wd(q) = dd; wc{q} = struct('case', c.name, 'd', d); end, end, end
    end
    for df = DF, for dr = DR, rz = df + (dr - df) * [PT.x] / L; mn = [PT.z] + rz - wd; G(end + 1, :) = [mf mr sm df dr mn]; end, end %#ok<AGROW>
    if mf == 1 && mr == 1 && isinf(sm), W0 = wc; WD0 = wd; end
end, end, end
say('\nbaseline worst drops (mm): %s\n', strjoin(arrayfun(@(q) sprintf('%s %.1f', PT(q).n, WD0(q)), 1:numel(PT), 'UniformOutput', false), ' | '));
d = W0{2}.d; say('  floor-front worst case %s: corners FL %.1f FR %.1f RL %.1f RR %.1f -> heave %.1f, pitch %.1f, roll %.1f mm\n', W0{2}.case, d, mean(d), ((d(1) + d(2)) - (d(3) + d(4))) / 2, ((d(1) + d(3)) - (d(2) + d(4))) / 2);
ok = all(G(:, 7:end) >= 5, 2);   % every point except the FW (col 6; FW height is chosen afterwards) clears by 5 mm
say('\ncombos: %d, floor / frame / sump legal: %d\n', size(G, 1), nnz(ok));
cost = G(:, 1) + G(:, 2) + 0.05 * (G(:, 4) + G(:, 5)) + 0.5 * isfinite(G(:, 3)); Gk = G(ok, :); [~, o] = sort(cost(ok)); Gk = Gk(o, :);
say('cheapest legal combos (front mult, rear mult, packer s_max, raise F, raise R | dynamic min per point):\n'); for i = 1:min(8, size(Gk, 1)), say('  %s\n', mat2str(round(Gk(i, :), 1))); end
% picks: cheapest overall, cheapest with no ride raise, cheapest with packers only (mult 1)
pick = {}; if ~isempty(Gk), pick{end + 1} = Gk(1, :); end
g1 = Gk(Gk(:, 4) == 0 & Gk(:, 5) == 0, :); if ~isempty(g1), pick{end + 1} = g1(1, :); end
g2 = Gk(Gk(:, 1) == 1 & Gk(:, 2) == 1, :); if ~isempty(g2), pick{end + 1} = g2(1, :); end
R = struct([]);
for k = 1:numel(pick)
    p = pick{k}; c = applyRH(cB, p, sp); S = fsScoreCar(c, ctx, 'qss'); y = pts(S); fwMin = info0.hFW0 - p(6) + 5 + 0;   % FW static height needed for +5 dynamic
    hReq = info0.hFW0 - (p(6) - 5);   % p(6) = FW dynamic min at hFW0 -> lowest legal static FW height = hFW0 - (p(6) - 5)
    say('PICK %d %s: capped %.3f (%+.3f) uncapped %.4f (%+.3f) FSG %.4f (%+.3f) | times %s | lowest legal FW static height %.1f mm\n', k, mat2str(round(p(1:5), 2)), y(1), y(1) - pts(SB) * [1;0;0], y(2), y(2) - pts(SB) * [0;1;0], y(3), y(3) - pts(SB) * [0;0;1], mat2str(round(S.times(:)', 3)), hReq);
    R(end + 1).p = p; R(end).S = S; R(end).hReq = hReq; R(end).c = c; %#ok<SAGROW>
end
if isempty(R), say('NO legal combination in the grid\n'); fclose(fid); return, end
[~, ib] = max(arrayfun(@(r) r.S.pointsUncapped.total, R)); B = R(ib); say('\nRH1 BEST (uncapped): %s, lowest legal FW static height %.1f mm\n', mat2str(round(B.p(1:5), 2)), B.hReq);
mapAt = @(P, h) mapStatic(info0, P, h);
for h = [50 60 70 80]
    if h < B.hReq, say('  FW %d mm: NOT legal at RH1 (needs >= %.1f)\n', h, B.hReq); continue, end
    c = B.c; [c.aero.maps.full, c.aero.maps.wings] = deal(aeroMapParts(info0.m0f, P0, 'full', h, 'BA0'), aeroMapParts(info0.m0w, P0, 'wings', h, 'BA0')); c = shiftMaps(c, B.p); S = fsScoreCar(c, ctx, 'qss'); y = pts(S); s3 = mapAt(P0, h);
    say('  FW %d mm (legal): ClA %.4f CdA %.4f CoP %.4f | capped %.3f uncapped %.4f FSG %.4f | times %s\n', h, s3, y, mat2str(round(S.times(:)', 3)));
end
hb = max(50, ceil(B.hReq / 5) * 5); fF = @(k) mapAt(scaleFW(P0, k), hb) * [0; 0; 1] - 0.45; try, kF = fzero(fF, [0.5 2.5]); catch, kF = NaN; end
if isfinite(kF)
    P = scaleFW(P0, kF); c = B.c; [c.aero.maps.full, c.aero.maps.wings] = deal(aeroMapParts(info0.m0f, P, 'full', hb, 'BA0'), aeroMapParts(info0.m0w, P, 'wings', hb, 'BA0')); c = shiftMaps(c, B.p); S = fsScoreCar(c, ctx, 'qss'); y = pts(S); s3 = mapAt(P, hb); s0 = mapAt(P0, hb);
    say('FW ClA x %.3f at FW %d mm (CoP 0.45): ClA %.4f CdA %.4f (%+.4f vs unscaled) CoP %.4f | capped %.3f uncapped %.4f FSG %.4f | vs car (b) %s | times %s\n', kF, hb, s3, s3(2) - s0(2), s3(3), y, mat2str(round(y - pts(SB), 3)), mat2str(round(S.times(:)', 3)));
else, say('FW scale to CoP 0.45 not reachable at %d mm\n', hb); end
save(fullfile(RD, 'rh1.mat'), 'G', 'PT', 'R', 'B', 'kw', 'sp'); fclose(fid);

function c = applyRH(c, p, sp)
c = shiftMaps(c, p);
for i = 1:numel(sp), q = strsplit(sp{i}, '.'); q = q(2:end); S = struct('type', repmat({'.'}, 1, numel(q)), 'subs', q); v = subsref(c, S);
    if contains(lower(sp{i}), 'front'), m = p(1); elseif contains(lower(sp{i}), 'rear'), m = p(2); else, continue, end; c = subsasgn(c, S, v * m); end
end
function c = shiftMaps(c, p)
mf = fieldnames(c.aero.maps); for i = 1:numel(mf), m = c.aero.maps.(mf{i}); if isstruct(m) && isfield(m, 'hF_mm'), m.hF_mm = m.hF_mm - p(4); m.hR_mm = m.hR_mm - p(5); c.aero.maps.(mf{i}) = m; end, end
end
function s = mapStatic(info0, P, h)
m = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); iF = find(m.hF_mm == 35); iR = find(m.hR_mm == 45); s = [m.ClA(iF, iR) m.CdA(iF, iR) m.CoP(iF, iR)];
end
function P = scaleFW(P, k)
P.fw.ClA = P.fw.ClA * k; P.fw.CdAp = P.fw.CdAp * k; P.fw.CdAi = P.fw.CdAi * k^2;
end
function L = findFields(s, pat, p)
if nargin < 3, p = 'car'; end; L = {};
if ~isstruct(s) || ~isscalar(s), return, end
f = fieldnames(s); for i = 1:numel(f), v = s.(f{i}); q = [p '.' f{i}];
    if isstruct(v) && isscalar(v), L = [L, findFields(v, pat, q)]; elseif isnumeric(v) && isscalar(v) && ~isempty(regexp(f{i}, pat, 'once')), L{end + 1} = q; end %#ok<AGROW>
end
end
