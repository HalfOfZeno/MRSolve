% mc_mr003_d.m (21 Nov 2026: copy of mc_mr003.m (fixed mcApply) on car (d) = mass_r6p3e_r3.mat; only the car file and output names changed) - orig. header: (21 Nov 2026, SHADOW runs/_dev/mhb/rad; queue item 7) - Monte Carlo robustness of the MR003 score, the SAME method and parameter spreads as
% solveline/stages/stageMonteCarlo (factors read from the car: aero.cfdFactorUncertainty -> CFD downforce factor + CdA band, driver.skillUncertainty, tyre grip
% held when inactive; face-centred CCF design scored with fsScoreCar, quadratic surrogate of every event time, 20000 seeded samples through fsScoreTimes,
% leave-one-out gate 3 pts). Car: the item-6 MR003 car (mass_r6p3e.mat: BA1 body-aero + radiator Config A + the r6.3e mass roll-up). The tracked stage is not
% touched (it needs a spec name; this car is built in the job). Helper functions copied from stageMonteCarlo.
R0_ = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0_); OD = fullfile(R0_, 'runs', '_dev', 'mhb', 'rad'); addpath(fullfile(R0_, 'runs', '_dev', 'body', 'work', 'helpers'), '-begin'); rehash;
fM_ = fullfile(OD, 'mass_r6p3e_r3.mat'); Lm = load(fM_); car = Lm.cM; % car (d1) (lead decision 21 Nov: RH package ADOPTED) = car (d) + front springs x1.5 + front static ride +10 (maps read at hF + 10) + FW static 50 (r3 wing parts); front packer 25 mm = clearance model only (qss has no packer)
addpath(fullfile(R0_, 'runs', '_dev', 'aero2'), '-begin'); rehash; Lb0_ = load(fullfile(R0_, 'runs', '_dev', 'body', 'work', 'base_car.mat')); i0_ = Lb0_.info0; P3_ = Lm.P3;
car.setup.springRateFront_Npmm = car.setup.springRateFront_Npmm * 1.5; car.aero.maps.full = aeroMapParts(i0_.m0f, P3_, 'full', 50, 'BA0'); car.aero.maps.wings = aeroMapParts(i0_.m0w, P3_, 'wings', 50, 'BA0');
mf_ = fieldnames(car.aero.maps); for i_ = 1:numel(mf_), m_ = car.aero.maps.(mf_{i_}); if isstruct(m_) && isfield(m_, 'hF_mm'), m_.hF_mm = m_.hF_mm - 10; car.aero.maps.(mf_{i_}) = m_; end, end
cM = car; Sd1_ = fsScoreCar(car, ctx_tmp_(R0_), 'qss'); SM = Sd1_; P3 = P3_; save(fullfile(OD, 'mass_r6p3e_r3_d1.mat'), 'cM', 'SM', 'P3'); fprintf('car (d1) saved: capped %.3f uncapped %.4f FSG %.4f | times %s\n', SM.pointsCapped.total, SM.pointsUncapped.total, SM.stretch.pointsCapped.total, mat2str(round(SM.times(:)', 3))); fM_ = fullfile(OD, 'mass_r6p3e_r3_d1.mat'); fprintf('MC car: %s\n', fM_); Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat'), 'ctx'); ctx = Cc.ctx;
fid = fopen(fullfile(OD, 'mc_mr003_d1.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
proto = struct('name', '', 'path', '', 'mode', 'set', 'dist', 'truncnormal', 'mean', NaN, 'sd', NaN, 'lo', NaN, 'hi', NaN, 'source', '');
[F, held] = mcCarFactors(car, proto); for w = held, say('held: %s\n', w{1}); end
k = numel(F); for j = 1:k, say('factor %-24s %-14s %-6s %s mean %.3f sd %.3f on [%.3f %.3f]\n', F(j).name, F(j).path, F(j).mode, F(j).dist, F(j).mean, F(j).sd, F(j).lo, F(j).hi); end
c = arrayfun(@(f) (f.lo + f.hi) / 2, F); h = arrayfun(@(f) (f.hi - f.lo) / 2, F); zMean = (arrayfun(@(f) f.mean, F) - c) ./ h;
% TEST (21 Nov, coordinator): the CdA factor must reach the map-based aero (e106 designs 1 and 4 scored identically). Score the centre point with CdA lo / hi.
jC = find(strcmp({F.path}, 'aero.CD'), 1);
if ~isempty(jC), xa = c; xb = c; xa(jC) = F(jC).lo; xb(jC) = F(jC).hi; Sa = fsScoreCar(mcApply(car, F, xa), ctx, 'qss'); Sb = fsScoreCar(mcApply(car, F, xb), ctx, 'qss');
    say('TEST CdA factor %.3f vs %.3f: uncapped %.4f vs %.4f (endurance lap %.3f vs %.3f s)\n', F(jC).lo, F(jC).hi, Sa.pointsUncapped.total, Sb.pointsUncapped.total, Sa.times(end), Sb.times(end));
    if abs(Sa.pointsUncapped.total - Sb.pointsUncapped.total) < 1e-6, fclose(fid); error('mc:CdA', 'CdA factor still has no effect - MC aborted'); end, end
Z = ccfDesign(k); X = c + Z .* h; n = size(Z, 1); Y = []; P = struct('uncapped', NaN(n, 1), 'capped', NaN(n, 1)); t0 = tic;
for i = 1:n
    S = fsScoreCar(mcApply(car, F, X(i, :)), ctx, 'qss'); [y, nmR, Lap] = mcRow(S); if isempty(Y), Y = NaN(n, numel(y)); end; Y(i, :) = y;
    P.uncapped(i) = S.pointsUncapped.total; P.capped(i) = S.pointsCapped.total; say('  design %2d %s: capped %.3f uncapped %.3f (%.0f s)\n', i, mat2str(X(i, :), 4), P.capped(i), P.uncapped(i), toc(t0));
end
M = quadSurrogate(Z, Y); looE = NaN(n, 1);
for i = 1:n, R = fsScoreTimes(mcTimes(Y(i, :) - M.loo(i, :), nmR, Lap, ctx), ctx, 'auto'); looE(i) = R.totalUncapped - P.uncapped(i); end
s = RandStream('mt19937ar', 'Seed', 1); U = rand(s, 20000, k); Xs = zeros(size(U)); for j = 1:k, Xs(:, j) = truncnormSample(F(j), U(:, j)); end
Ys = quadSurrogate(M, (Xs - c) ./ h); N = size(Ys, 1); uc = NaN(N, 1); cp = uc; pe = NaN(N, 4);
for i = 1:N, R = fsScoreTimes(mcTimes(Ys(i, :), nmR, Lap, ctx), ctx, 'auto'); uc(i) = R.totalUncapped; cp(i) = R.totalCapped; pe(i, :) = R.perEventCapped; end
q = @(x, p) mcQ(x, p);
say('\nMC (20000 samples, seed 1): uncapped mean %.2f sd %.2f P10 %.2f P50 %.2f P90 %.2f | capped mean %.2f sd %.2f P10 %.2f P50 %.2f P90 %.2f\n', mean(uc), std(uc), q(uc, .1), q(uc, .5), q(uc, .9), mean(cp), std(cp), q(cp, .1), q(cp, .5), q(cp, .9));
say('per event capped P10 %s | P50 %s | P90 %s\n', mat2str(q(pe, .1), 4), mat2str(q(pe, .5), 4), mat2str(q(pe, .9), 4));
say('surrogate leave-one-out max |error| %.2f pts uncapped (gate 3) -> %s\n', max(abs(looE)), char(string(max(abs(looE)) <= 3)));
vs = zeros(1, k); for j = 1:k, Zj = repmat(zMean, 4000, 1); Zj(:, j) = (Xs(1:4000, j) - c(j)) / h(j); Yj = quadSurrogate(M, Zj); cj = NaN(4000, 1); for i = 1:4000, R = fsScoreTimes(mcTimes(Yj(i, :), nmR, Lap, ctx), ctx, 'auto'); cj(i) = R.totalCapped; end, vs(j) = var(cj); end
say('variance share (capped, main effects): %s\n', strjoin(arrayfun(@(j) sprintf('%s %.2f', F(j).name, vs(j) / sum(vs)), 1:k, 'UniformOutput', false), ', '));
save(fullfile(OD, 'mc_mr003_d1.mat'), 'F', 'Z', 'X', 'Y', 'P', 'M', 'looE', 'uc', 'cp', 'pe', 'vs'); fclose(fid);

function [F, held] = mcCarFactors(car, proto)
F = proto([]); held = {};
au = getNested(car, 'aero.cfdFactorUncertainty', []);
if isstruct(au) && mcActive(au)
    F(end + 1) = mcFill(proto, 'CFD downforce factor', 'aero.cfdFactor', 'set', au);
    if isfield(au, 'CdA_band') && au.CdA_band > 0, b = au.CdA_band; F(end + 1) = mcFill(proto, 'CdA factor', 'aero.CD', 'scale', struct('dist', 'truncnormal', 'mean', 1, 'sd', b / 2, 'lo', 1 - b, 'hi', 1 + b)); end
end
du = getNested(car, 'driver.skillUncertainty', []); if isstruct(du) && mcActive(du), F(end + 1) = mcFill(proto, 'driver skill', 'driver.skill', 'set', du); end
tu = getNested(car, 'tires.gripUncertainty', []);
if isstruct(tu) && ~mcActive(tu), held{end + 1} = sprintf('tyre grip held at nominal (tires.gripUncertainty.active = false): %s', getfield_or(tu, 'heldReason', ''));
elseif isstruct(tu), qn = 'muY'; if isfield(tu, 'quantity'), qn = char(tu.quantity); end; F(end + 1) = mcFill(proto, sprintf('tyre grip (%s scale)', qn), qn, 'tirePhysical', tu); end
end
function f = mcFill(f, name, path, mode, u)
f.name = name; f.path = path; f.mode = mode; for g = {'dist', 'mean', 'sd', 'lo', 'hi', 'source'}, if isfield(u, g{1}), f.(g{1}) = u.(g{1}); end, end
if strcmp(f.dist, 'uniform') && isnan(f.mean), f.mean = (f.lo + f.hi) / 2; end
end
function a = mcActive(u)
a = ~isfield(u, 'active') || isempty(u.active) || logical(u.active);
end
function c = mcApply(c, F, x)
for j = 1:numel(F)
    if strcmp(F(j).mode, 'tirePhysical'), p0 = tirePhysicalParams(c.tires); [tp, ok] = tireFromPhysical(c.tires, struct(F(j).path, x(j) * p0.(F(j).path))); if ~ok, error('mc:tire', 'tyre factor'); end, c.tires = tp; continue, end
    p = strsplit(F(j).path, '.'); S = struct('type', repmat({'.'}, 1, numel(p)), 'subs', p);
    if strcmp(F(j).path, 'aero.CD') && isfield(c, 'aero') && isfield(c.aero, 'maps') && isstruct(c.aero.maps)
        % map-based aero (body-aero BA1 cars): the drag lives in the aero maps, not aero.CD -> scale every map's CdA table (and aero.CD if present)
        mf = fieldnames(c.aero.maps); for q = 1:numel(mf), if isstruct(c.aero.maps.(mf{q})) && isfield(c.aero.maps.(mf{q}), 'CdA'), c.aero.maps.(mf{q}).CdA = c.aero.maps.(mf{q}).CdA * x(j); end, end
        try, c = subsasgn(c, S, subsref(c, S) * x(j)); catch, end
        continue
    end
    if strcmp(F(j).mode, 'set'), c = subsasgn(c, S, x(j)); else, c = subsasgn(c, S, subsref(c, S) * x(j)); end
end
end
function [y, nm, L] = mcRow(S)
t = S.timesRaw; nA = numel(t.autocross_s); nE = numel(t.endurance_s); y = [t.accel_s, t.skidpad_s, t.autocross_s(:)', t.endurance_s(:)'];
nm = [{'accel_s', 'skidpad_s'}, arrayfun(@(i) sprintf('autocross_s(%d)', i), 1:nA, 'UniformOutput', false), arrayfun(@(i) sprintf('endurance_s(%d)', i), 1:nE, 'UniformOutput', false)]; L = [];
if isfield(t, 'enduranceFuel_kg'), y = [y, t.enduranceFuel_kg(:)']; nm = [nm, arrayfun(@(i) sprintf('enduranceFuel_kg(%d)', i), 1:nE, 'UniformOutput', false)]; L = t.enduranceLapLength_m(:)'; end
end
function t = mcTimes(y, names, Lap, ctx)
nA = numel(ctx.tracks.autocross); nE = numel(ctx.tracks.endurance);
t = struct('accel_s', y(1), 'skidpad_s', y(2), 'autocross_s', y(2 + (1:nA)), 'endurance_s', y(2 + nA + (1:nE)));
if numel(names) > 2 + nA + nE, t.enduranceFuel_kg = y(2 + nA + nE + (1:nE)); t.enduranceLapLength_m = Lap; end
end
function q = mcQ(x, p)
x = sort(x, 1); n = size(x, 1); r = min(max(p * n + 0.5, 1), n); lo = floor(r); hi = ceil(r); f = r - lo; q = (1 - f) * x(lo, :) + f * x(hi, :);
end

function ctx = ctx_tmp_(R0_)
Cc = load(fullfile(R0_, 'data', 'scoring', 'FS2027_ctx_v2c.mat'), 'ctx'); ctx = Cc.ctx;
end
