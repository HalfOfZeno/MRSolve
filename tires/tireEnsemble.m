function E = tireEnsemble(tp0, opts)
%TIREENSEMBLE Scenario set spanning the tyre uncertainty box.
%
%   E = tireEnsemble(tp0)              nominal + one-at-a-time lo/hi scenarios (MF scaling factors, tp0.unc)
%   E = tireEnsemble(tp0, opts)        opts.nLHS (default 0) adds that many Latin-hypercube joint samples, opts.seed
%   opts.mode  'factors' (default, the 24 Oct 2026 box on MF scale factors, below) | 'physical' (8 Nov 2026: the box
%              in PHYSICAL terms, tirePhysicalBox.m, refitted per sample by tireFromPhysical.m)
%   opts.box   physical mode: a tirePhysicalBox-like struct to use instead of tirePhysicalBox(tp0)
%   opts.pressure_kPa  physical mode: the setup (hot) pressure every scenario runs at (default: the nominal, so the
%              MF 6.1 pressure coefficients have no effect); opts.factors: physical mode, the subset of box rows to
%              vary (default all)
%   E(k).name, E(k).tp (full tyre struct), E(k).f (the factor values), E(k).kind ('nominal' | 'oat' | 'lhs'),
%   E(k).info (physical mode: tireFromPhysical's admissibility info)
%
% FACTORS mode (see tire_params_prior.m): lambdaMu scales the whole mu(Fz) curve (pDy1, pDy2, pDx1, pDx2) and the
% muyAssumed the kinematics uses; loadSens is the ratio pDy2 / pDy1 (pDx2 keeps its nominal ratio to pDy2); pKy1scale /
% pKx1scale scale the stiffnesses; pDy3 is absolute; sigmaScale scales both relaxation lengths.
% PHYSICAL mode: mu_y, load sensitivity, C_alpha, its saturation load, the brush-relative peak slip angle, the sliding
% ratio, camber stiffness and optimum lean, relaxation length, C_kappa and the brush-relative peak slip ratio, plus the MF 6.1
% pressure sensitivities (Heissing & Ersoy 2011 sec 2.2.2: MF coefficients are abstract - sample what is physical).
% Joint LHS samples that are not admissible MF curves (tireFromPhysical ok = false) are redrawn (up to 50 times, then an
% error); a one-at-a-time box edge that is not admissible is an error (the box itself needs fixing).
if nargin < 2 || isempty(opts), opts = struct(); end
nLHS = getfield_or(opts, 'nLHS', 0);
seed = getfield_or(opts, 'seed', 1);
mode = lower(getfield_or(opts, 'mode', 'factors'));
switch mode
    case 'factors', E = factorEnsemble(tp0, nLHS, seed);
    case 'physical', E = physicalEnsemble(tp0, nLHS, seed, opts);
    otherwise, error('tireEnsemble:mode', 'opts.mode must be ''factors'' or ''physical'' (got ''%s'').', mode);
end
end

% ======================================================================= factors (24 Oct 2026, unchanged)
function E = factorEnsemble(tp0, nLHS, seed)
if ~isfield(tp0, 'unc'), error('tireEnsemble:noBox', 'The tyre has no uncertainty box (tp.unc); use tire_params_prior().'); end
u = tp0.unc;
if ~isfield(u, 'loadSens')     % a car saved with the pre-24-Oct box (absolute pDy2): use the current prior's box
    u = tire_params_prior().unc;
end
names = {'lambdaMu', 'loadSens', 'pKy1scale', 'pDy3', 'pKx1scale', 'sigmaScale'};
nom = struct('lambdaMu', 1, 'loadSens', tp0.pDy2 / tp0.pDy1, 'pKy1scale', 1, 'pDy3', tp0.pDy3, 'pKx1scale', 1, 'sigmaScale', 1);
lo = cellfun(@(n) u.(n)(1), names); hi = cellfun(@(n) u.(n)(2), names);
E = struct('name', {}, 'tp', {}, 'f', {}, 'kind', {}, 'info', {});
E(end+1) = make('nominal', nom, 'nominal');
for i = 1:numel(names)
    f = nom; f.(names{i}) = lo(i); E(end+1) = make([names{i} '-lo'], f, 'oat'); %#ok<AGROW>
    f = nom; f.(names{i}) = hi(i); E(end+1) = make([names{i} '-hi'], f, 'oat'); %#ok<AGROW>
end
if nLHS > 0
    rng(seed);
    n = numel(names);
    U = zeros(nLHS, n);
    for j = 1:n, U(:, j) = (randperm(nLHS)' - rand(nLHS, 1)) / nLHS; end
    for k = 1:nLHS
        f = nom;
        for j = 1:n, f.(names{j}) = lo(j) + U(k, j) * (hi(j) - lo(j)); end
        E(end+1) = make(sprintf('LHS-%02d', k), f, 'lhs'); %#ok<AGROW>
    end
end
    function s = make(name, f, kind)
        s.name = name; s.f = f; s.kind = kind; s.tp = applyTireFactors(tp0, f); s.info = struct();
    end
end

function tp = applyTireFactors(tp0, f)
tp = tp0;
tp.pDy1 = tp0.pDy1 * f.lambdaMu;  tp.pDx1 = tp0.pDx1 * f.lambdaMu;
tp.pDy2 = f.loadSens * tp.pDy1;   tp.pDx2 = tp.pDy2 * (tp0.pDx2 / tp0.pDy2);
tp.pDy3 = f.pDy3;
tp.pKy1 = tp0.pKy1 * f.pKy1scale; tp.pKx1 = tp0.pKx1 * f.pKx1scale;
tp.sigma_y0 = tp0.sigma_y0 * f.sigmaScale; tp.sigma_x0 = tp0.sigma_x0 * f.sigmaScale;
tp.muy0 = tp.pDy1; tp.mux0 = tp.pDx1;
if isfield(tp0, 'muyAssumed'), tp.muyAssumed = tp0.muyAssumed * f.lambdaMu; end
end

% ======================================================================= physical (8 Nov 2026)
function E = physicalEnsemble(tp0, nLHS, seed, opts)
B = getfield_or(opts, 'box', []);
if isempty(B), B = tirePhysicalBox(tp0); end
use = getfield_or(opts, 'factors', B.names);
if ischar(use), use = {use}; end
[tf, idx] = ismember(use, B.names);
if ~all(tf), error('tireEnsemble:factor', 'Unknown physical factor(s): %s.', strjoin(use(~tf), ', ')); end
pNom = B.pressure.nominal_kPa;
pSet = getfield_or(opts, 'pressure_kPa', pNom);
nom = cell2struct(num2cell(B.nominal(:)), B.names(:), 1);
E = struct('name', {}, 'tp', {}, 'f', {}, 'kind', {}, 'info', {});
[s, ok, info] = build(nom);
if ~ok, error('tireEnsemble:nominal', 'The nominal physical tyre is not admissible: %s.', info.reason); end
E(end+1) = pack('nominal', nom, 'nominal', s, info);
for i = idx(:)'
    for side = {'lo', 'hi'}
        f = nom;
        if strcmp(side{1}, 'lo'), f.(B.names{i}) = B.lo(i); else, f.(B.names{i}) = B.hi(i); end
        [s, ok, info] = build(f);
        if ~ok, error('tireEnsemble:edge', 'Box edge %s-%s is not an admissible tyre (%s): fix tirePhysicalBox.', B.names{i}, side{1}, info.reason); end
        E(end+1) = pack([B.names{i} '-' side{1}], f, 'oat', s, info); %#ok<AGROW>
    end
end
if nLHS > 0
    sOld = rng; rng(seed, 'twister');                             % local, reproducible; the caller's stream is restored
    n = numel(idx);
    U = zeros(nLHS, n);
    for j = 1:n, U(:, j) = (randperm(nLHS)' - rand(nLHS, 1)) / nLHS; end
    for k = 1:nLHS
        u = U(k, :);
        for attempt = 1:51
            f = nom;
            for j = 1:n, i = idx(j); f.(B.names{i}) = B.lo(i) + u(j) * (B.hi(i) - B.lo(i)); end
            [s, ok, info] = build(f);
            if ok, break, end
            if attempt == 51, rng(sOld); error('tireEnsemble:reject', 'LHS sample %d: no admissible redraw in 50 tries (%s).', k, info.reason); end
            u = rand(1, n);                                       % redraw this row (keeps the other rows' strata)
        end
        E(end+1) = pack(sprintf('LHS-%02d', k), f, 'lhs', s, info); %#ok<AGROW>
    end
    rng(sOld);
end
    function [tp, ok, info] = build(f)
        ph = struct();
        for jj = 1:numel(B.names)
            if strcmp(B.basis{jj}, 'physical'), ph.(B.names{jj}) = f.(B.names{jj}); end
        end
        [tp, ok, info] = tireFromPhysical(tp0, ph);
        tp.ppy1 = f.ppy1; tp.ppy3 = f.ppy3; tp.ppx3 = f.ppy3; tp.pfz1 = f.pfz1;   % mu_x follows mu_y's pressure trend
        tp.pressureNominal_kPa = pNom; tp.pressure_kPa = pSet;
        if ok, ok = tireModelChecks(tp).ok; if ~ok, info.reason = 'tireModelChecks failed'; end, end
    end
end

function s = pack(name, f, kind, tp, info)
s = struct('name', name, 'tp', tp, 'f', f, 'kind', kind, 'info', info);
end
