% aero_cop_r0.m (21 Nov 2026, SHADOW runs/_dev/mhb/rad; queue item 5) - aero balance on the body-aero BA1 car (static CoP 0.326 front share).
% (1) the MRSolve optimum: fsScoreCar over a pure CoP shift (a2Scale, maps shifted, ClA / CdA held); quadratic fit of uncapped / capped / FSG points.
% (2) the cheapest physical change that moves the static CoP (35 / 45 mm ride heights) to that optimum, each built through aeroMapParts on the BA1 parts
%     and scored: (a) front-wing static height hFW0 (the map family; T 2.2.1 30 mm floor), (b) front-wing flap / AoA as a ClA scale on the rev B FW tables
%     (profile drag x k, induced x k^2) [A: a stand-in for the r3 flap sweep], (c) rear-wing flap as a ClA scale (CdA x (0.35 + 0.65 k^2)) [A], (d) BA1 diffuser angle th2.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; BD = fullfile(R0_, 'runs', '_dev', 'body'); W_ = fullfile(BD, 'work'); cd(R0_);
addpath(fullfile(W_, 'helpers'), '-begin'); addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash;
Lc = load(fullfile(W_, 'base_car.mat')); car0 = Lc.car0; info0 = Lc.info0; Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1});
Lb = load(fullfile(W_, 'b015_BA1.mat')); dz = Lb.dzBA1; [cB, rB] = bodyBuildCar(car0, info0, dz); SB = Lb.SBA1; P0 = rB.P;
fid = fopen(fullfile(R0_, 'runs', '_dev', 'mhb', 'rad', 'aero_cop_r0.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
pts = @(S) [S.pointsCapped.total S.pointsUncapped.total S.stretch.pointsCapped.total];
say('BA1 base: static ClA %.4f CdA %.4f CoP %.4f | points capped / uncapped / FSG %s (b015 record)\n', rB.static, mat2str(pts(SB), 7));
% (1) CoP sweep
dC = [-0.04 0.04 0.08 0.12 0.16]; Y = zeros(numel(dC) + 1, 3); Y(1, :) = pts(SB); X = [0 dC];
for k = 1:numel(dC), t0 = tic; S = fsScoreCar(a2Scale(cB, 1, 1, dC(k)), ctx, 'qss'); Y(k + 1, :) = pts(S); say('  CoP %+.2f (%.3f): capped %.3f uncapped %.4f FSG %.4f | times %s (%.0f s)\n', dC(k), rB.static(3) + dC(k), Y(k + 1, :), mat2str(round(S.times(:)', 3)), toc(t0)); end
opt = zeros(1, 3); for q = 1:3, p = polyfit(X, Y(:, q)', 2); opt(q) = -p(2) / (2 * p(1)); if p(1) >= 0, [~, im] = max(Y(:, q)); opt(q) = X(im); end, end
say('optimum CoP shift (quadratic fit): capped %+.3f, uncapped %+.3f, FSG %+.3f -> target CoP %.3f (uncapped fit; front share)\n', opt, rB.static(3) + opt(2));
dT = opt(2); tgt = rB.static(3) + dT; [~, iu] = max(Y(:, 2)); say('best sampled uncapped: shift %+.2f (%.4f)\n', X(iu), Y(iu, 2));
% helper: static map of a parts set
mapAt = @(P, h) mapStatic(info0, P, h);
% (2a) front-wing static height
hs = [90 80 70 60 50 40 35]; cs = zeros(size(hs)); for k = 1:numel(hs), s3 = mapAt(P0, hs(k)); cs(k) = s3(3); end
say('FW static height sweep: %s -> CoP %s\n', mat2str(hs), mat2str(round(cs, 4)));
opts = {};
if (tgt - cs(1)) * (cs(end) - cs(1)) > 0 && abs(tgt - cs(1)) <= abs(cs(end) - cs(1)), hT = interp1(cs, hs, tgt); opts(end + 1, :) = {sprintf('(a) FW static height %.1f mm', hT), P0, hT}; else, opts(end + 1, :) = {sprintf('(a) FW static height 35 mm (target not reachable: CoP %.4f)', cs(end)), P0, 35}; end
% (2b) FW ClA scale
fF = @(k) mapAt(scaleFW(P0, k), info0.hFW0) * [0; 0; 1] - tgt; try, kF = fzero(fF, [0.5 2.5]); catch, kF = NaN; end
if isfinite(kF), opts(end + 1, :) = {sprintf('(b) FW ClA x %.3f (flap / AoA)', kF), scaleFW(P0, kF), info0.hFW0}; end
% (2c) RW ClA scale
fR = @(k) mapAt(scaleRW(P0, k), info0.hFW0) * [0; 0; 1] - tgt; try, kR = fzero(fR, [0.3 1.5]); catch, kR = NaN; end
if isfinite(kR), opts(end + 1, :) = {sprintf('(c) RW ClA x %.3f (flap)', kR), scaleRW(P0, kR), info0.hFW0}; end
% (2d) diffuser angle
th = [12 14 16 18 20 22 24]; cth = zeros(size(th)); okR = false(size(th));
for k = 1:numel(th), F2 = dz.floor; F2.th2_deg = th(k); [~, r2] = bodyBuildCar(car0, info0, setfield(dz, 'floor', F2)); cth(k) = r2.static(3); okR(k) = all(r2.rules.rows.ok); end
say('diffuser th2 sweep %s -> CoP %s, floor rules ok %s\n', mat2str(th), mat2str(round(cth, 4)), mat2str(okR));
if min(cth) <= tgt && tgt <= max(cth), [cs2, ia] = unique(cth); thT = interp1(cs2, th(ia), tgt); F2 = dz.floor; F2.th2_deg = thT; [~, r2] = bodyBuildCar(car0, info0, setfield(dz, 'floor', F2)); opts(end + 1, :) = {sprintf('(d) diffuser th2 %.1f deg', thT), r2.P, info0.hFW0}; end
% score every option
for k = 1:size(opts, 1)
    c = cB; P = opts{k, 2}; c.aero.maps.full = aeroMapParts(info0.m0f, P, 'full', opts{k, 3}, 'BA0'); c.aero.maps.wings = aeroMapParts(info0.m0w, P, 'wings', opts{k, 3}, 'BA0');
    s3 = mapAt(P, opts{k, 3}); t0 = tic; S = fsScoreCar(c, ctx, 'qss'); y = pts(S);
    say('OPTION %-44s static ClA %.4f CdA %.4f CoP %.4f | capped %.3f (%+.3f) uncapped %.4f (%+.3f) FSG %.4f (%+.3f) | times %s (%.0f s)\n', opts{k, 1}, s3, y(1), y(1) - Y(1, 1), y(2), y(2) - Y(1, 2), y(3), y(3) - Y(1, 3), mat2str(round(S.times(:)', 3)), toc(t0));
end
save(fullfile(R0_, 'runs', '_dev', 'mhb', 'rad', 'aero_cop_r0.mat'), 'X', 'Y', 'opt', 'opts', 'cs', 'hs', 'th', 'cth', 'kF', 'kR'); fclose(fid);

function s = mapStatic(info0, P, h)
m = aeroMapParts(info0.m0f, P, 'full', h, 'BA0'); iF = find(m.hF_mm == 35); iR = find(m.hR_mm == 45); s = [m.ClA(iF, iR) m.CdA(iF, iR) m.CoP(iF, iR)];
end
function P = scaleFW(P, k)
P.fw.ClA = P.fw.ClA * k; P.fw.CdAp = P.fw.CdAp * k; P.fw.CdAi = P.fw.CdAi * k^2;
end
function P = scaleRW(P, k)
P.rw.ClA = P.rw.ClA * k; P.rw.CdA = P.rw.CdA * (0.35 + 0.65 * k^2);
end
