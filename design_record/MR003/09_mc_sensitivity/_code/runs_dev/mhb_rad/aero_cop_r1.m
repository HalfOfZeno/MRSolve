% aero_cop_r1.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad; queue item 5 re-run) - aero balance on the ITEM-6 r1 car (mass_r6p3e_r1.mat: item-6 rows + radiator / bodywork r1).
% (1) pure CoP-shift sweep (a2Scale) -> optimum CoP for this car;  (2) FW static height grid 35..60 mm (2.5) + 70 / 80 / 90, static CoP each;
% (3) ground clearance per height: T 2.2.1 static >= 30 mm, and dynamic: front / rear axle ride-height change from the lap-sim ggv corner loads (r6.3e frame cases,
%     true-mass: worst braking pitch and aero heave), wheel rate (carDerive) in series with the tyre rate (found in the car struct, else 140 N/mm [A]);
%     drop at a point X = dF + (dF - dR) * (-X / L) (rigid pitch about the axles). Points checked: FW lowest point = hFW0 at its front-most X -839 (aero rev B: endplates
%     and main plane bottom at hFW0), floor front lowest Z 34.3 at X -101.5 and floor rear (fences) Z 44.0 at X 1400 (bodywork r0 rules table). Dynamic margin >= 5 mm [A].
% (4) score heights 35..60 (5 mm) and the best legal one; option (b) FW ClA scale to the target CoP at the base height and at the best legal height.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; BD = fullfile(R0_, 'runs', '_dev', 'body'); W_ = fullfile(BD, 'work'); cd(R0_); RD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad');
addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
L6 = load(fullfile(RD, 'mass_r6p3e_r1.mat')); cB = L6.cM; SB = L6.SM; P0 = L6.SC(1).P; E = getfield(load(fullfile(R0_, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e');
fid = fopen(fullfile(RD, 'aero_cop_r1.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total]; mapAt = @(P, h) mapStatic(info0, P, h); s0 = mapAt(P0, info0.hFW0);
mc = cB.mass.components; m = [mc.mass_kg]; fs = 1 - (m * [mc.x_mm]' / sum(m)) / (1000 * cB.geometry.wheelbase_m);
say('item-6 r1 car: %.2f kg, front share %.4f, hFW0 %.1f, static ClA %.4f CdA %.4f CoP %.4f | capped %.3f uncapped %.4f FSG %.4f\n', sum(m), fs, info0.hFW0, s0, pts(SB));
% (1) CoP sweep
dC = [-0.04 0.04 0.08 0.12]; X = [0 dC]; Y = zeros(numel(X), 3); Y(1, :) = pts(SB);
for k = 1:numel(dC), S = fsScoreCar(a2Scale(cB, 1, 1, dC(k)), ctx, 'qss'); Y(k + 1, :) = pts(S); say('  CoP %+.2f (%.3f): capped %.3f uncapped %.4f FSG %.4f\n', dC(k), s0(3) + dC(k), Y(k + 1, :)); end
opt = zeros(1, 3); for q = 1:3, p = polyfit(X, Y(:, q)', 2); opt(q) = -p(2) / (2 * p(1)); if p(1) >= 0, [~, im] = max(Y(:, q)); opt(q) = X(im); end, end
tgt = s0(3) + opt(2); say('optimum CoP shift: capped %+.3f uncapped %+.3f FSG %+.3f -> target CoP %.3f (uncapped; front share %.4f)\n', opt, tgt, fs);
% (3) dynamic ride-height changes
cD = carDerive(cB); kw = [cD.derived.wheelRateFront_Npmm cD.derived.wheelRateRear_Npmm]; [kt, ktSrc] = findTyreRate(cD); if isempty(kt), kt = 140; ktSrc = 'ASSUMED 140 N/mm'; end
ke = 1 ./ (1 ./ kw + 1 / kt); L = 1000 * cB.geometry.wheelbase_m; LC = E.cases; sFz = LC(1).staticFz;
say('wheel rates F %.1f R %.1f N/mm, tyre %.1f N/mm (%s) -> effective F %.1f R %.1f N/mm; L %.0f mm\n', kw, kt, ktSrc, ke, L);
pt = struct('name', {'FW lowest (front-most, X -839)', 'floor front (Z 34.3, X -101.5)', 'floor rear fences (Z 44.0, X 1400)'}, 'x', {-839, -101.5, 1400}, 'z0', {NaN, 34.3, 44.0});
drop = -inf(1, 3); dcase = cell(1, 3);
for i = 1:numel(LC)
    c = LC(i); if ~strcmp(c.kind, 'ggv'), continue, end
    for sd = 1:2   % each side (roll included: the loaded side drops most; FW tip |Y| 710 vs track 625 not amplified [A])
        if sd == 1, dF = (c.corners.FL(3) - sFz(1)) / ke(1); dR = (c.corners.RL(3) - sFz(3)) / ke(2); else, dF = (c.corners.FR(3) - sFz(2)) / ke(1); dR = (c.corners.RR(3) - sFz(4)) / ke(2); end
        for q = 1:3, d = dF + (dF - dR) * (-pt(q).x / L); if d > drop(q), drop(q) = d; dcase{q} = sprintf('%s, side %d (dF %.1f dR %.1f mm)', c.name, sd, dF, dR); end, end
    end
end
for q = 1:3, say('  worst dynamic drop at %-34s %5.1f mm in %s\n', pt(q).name, drop(q), dcase{q}); end
say('  floor: front dynamic %.1f mm, rear %.1f mm (static %.1f / %.1f, T 2.2.1 static 30)\n', pt(2).z0 - drop(2), pt(3).z0 - drop(3), pt(2).z0, pt(3).z0);
% (2) FW height grid
hs = [35:2.5:60 70 80 90]; cs = zeros(size(hs)); dyn = hs - drop(1); leg = hs >= 30 & dyn >= 5;
for k = 1:numel(hs), s3 = mapAt(P0, hs(k)); cs(k) = s3(3); end
say('\nFW height grid:\nhFW0_mm,static_CoP,FW_dynamic_min_mm,legal\n'); for k = 1:numel(hs), say('%.1f,%.4f,%.1f,%d\n', hs(k), cs(k), dyn(k), leg(k)); end
% (4) scoring
res = {};
hsc = [35 40 45 50 55 60]; if any(leg), hsc = unique([hsc hs(find(leg & abs(cs - tgt) == min(abs(cs(leg) - tgt)), 1))]); end
for h = hsc
    c = cB; c.aero.maps.full = aeroMapParts(info0.m0f, P0, 'full', h, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P0, 'wings', h, 'BA0'); S = fsScoreCar(c, ctx, 'qss'); y = pts(S); s3 = mapAt(P0, h);
    res(end + 1, :) = {sprintf('(a) FW height %.1f', h), h, y, leg(hs == h)}; %#ok<SAGROW>
    say('(a) FW static height %5.1f mm (%s): ClA %.4f CdA %.4f CoP %.4f | capped %.3f (%+.3f) uncapped %.4f (%+.3f) FSG %.4f (%+.3f) | times %s\n', h, lgs(leg(hs == h)), s3, y(1), y(1) - Y(1, 1), y(2), y(2) - Y(1, 2), y(3), y(3) - Y(1, 3), mat2str(round(S.times(:)', 3)));
end
lr = res(cell2mat(res(:, 4)), :); if isempty(lr), hB = info0.hFW0; say('NO scored height is legal\n'); else, [~, ib] = max(cellfun(@(y) y(2), lr(:, 3))); hB = lr{ib, 2}; end; say('BEST LEGAL setup-only (uncapped): FW height %.1f mm\n', hB);
for hb = unique([info0.hFW0 hB])
    fF = @(k) mapAt(scaleFW(P0, k), hb) * [0; 0; 1] - tgt; try, kF = fzero(fF, [0.5 2.5]); catch, kF = NaN; end
    if ~isfinite(kF), say('(b) FW ClA scale at %.1f mm: target %.3f not reachable in 0.5-2.5\n', hb, tgt); continue, end
    P = scaleFW(P0, kF); c = cB; c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', hb, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', hb, 'BA0'); S = fsScoreCar(c, ctx, 'qss'); y = pts(S); s3 = mapAt(P, hb);
    say('(b) FW ClA x %.3f at FW height %.1f mm: ClA %.4f CdA %.4f CoP %.4f | capped %.3f (%+.3f) uncapped %.4f (%+.3f) FSG %.4f (%+.3f) | times %s\n', kF, hb, s3, y(1), y(1) - Y(1, 1), y(2), y(2) - Y(1, 2), y(3), y(3) - Y(1, 3), mat2str(round(S.times(:)', 3)));
end
save(fullfile(RD, 'aero_cop_r1.mat'), 'X', 'Y', 'opt', 'tgt', 'hs', 'cs', 'dyn', 'leg', 'drop', 'res', 'kw', 'kt'); fclose(fid);

function s = lgs(b)
if b, s = 'legal'; else, s = 'NOT legal'; end
end
function s = mapStatic(info0, P, h)
m = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); iF = find(m.hF_mm == 35); iR = find(m.hR_mm == 45); s = [m.ClA(iF, iR) m.CdA(iF, iR) m.CoP(iF, iR)];
end
function P = scaleFW(P, k)
P.fw.ClA = P.fw.ClA * k; P.fw.CdAp = P.fw.CdAp * k; P.fw.CdAi = P.fw.CdAi * k^2;
end
function [kt, src] = findTyreRate(c)
kt = []; src = '';
stk = {c, 'car'};
while ~isempty(stk) && isempty(kt)
    s = stk{1, 1}; p = stk{1, 2}; stk(1, :) = [];
    if ~isstruct(s) || ~isscalar(s), continue, end
    fn = fieldnames(s);
    for i = 1:numel(fn)
        v = s.(fn{i}); q = [p '.' fn{i}];
        if isstruct(v) && isscalar(v), stk(end + 1, :) = {v, q}; %#ok<AGROW>
        elseif isnumeric(v) && isscalar(v) && ~isempty(regexpi(fn{i}, '^(kz|kt|k_z|verticalStiffness|vertStiff|tyreRate|tireRate|radialStiffness|Kz_.*|kz_.*|tyreRate_.*|tireRate_.*|verticalRate.*)$', 'once')) && v > 0
            kt = v; if kt > 5000, kt = kt / 1000; end; src = q; return
        end
    end
end
end
