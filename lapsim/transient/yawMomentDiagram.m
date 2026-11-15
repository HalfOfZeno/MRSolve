function mmd = yawMomentDiagram(car, V, opts)
%YAWMOMENTDIAGRAM Milliken Moment Method diagram at speed V: quasi-static
% lateral acceleration and yaw moment over a grid of chassis sideslip
% (beta) and road-wheel steer (delta), using the transient model's force
% evaluation (same tyres, same load transfer, same kinematic camber/toe).
% This is the classic stability / control map: the right-hand boundary is
% the trimmed maximum lateral acceleration, the slope of the constant-delta
% lines at the origin is the understeer gradient, and the yaw-moment
% margin at the limit says whether the car pushes or spins.
%
%   mmd = yawMomentDiagram(car, V)
%   mmd = yawMomentDiagram(car, V, opts)   opts.beta_deg (default -10:1:10),
%                                          opts.delta_deg (default 25 points
%                                          over +-max(12, 1.25 x Ackermann
%                                          steer for 2 g at V) deg),
%                                          opts.veh, opts.M (reuse)
%   mmd.beta_deg, mmd.delta_deg (grids), mmd.ay_g (nB x nD), mmd.N (yaw
%   moment, N m), mmd.CN = N/(m*g*L), mmd.trim (points with N = 0 along each
%   constant-delta line: ay_g and beta), mmd.ayMaxTrim_g,
%   mmd.stabilityIndexAtLimit (dN/dbeta at the trimmed limit, N m/deg;
%   POSITIVE = stable / front-limited "push", negative = the rear lets go
%   first), mmd.stabilityMoment_NmPerDeg (dN/dbeta at the origin, positive =
%   statically stable), mmd.controlMoment_NmPerDeg (dN/ddelta at the origin;
%   with the r = ay/V constraint this includes the yaw damping and can be
%   negative at low speed), mmd.understeerGradient_degPerG (from the delta
%   needed for trim vs ay: (delta - L/R)/ay, fitted over 0.1-0.5 g using
%   dedicated small-steer trims so it does not depend on the grid spacing)
%
% Sign conventions: x forward, y left, yaw left positive; beta = atan(v/u)
% positive when the velocity points left of the nose; delta positive = left
% steer. With beta > 0 all tyres push the car to the right; a positive
% (nose-left) yaw moment then REDUCES beta, so dN/dbeta > 0 is restoring.
if nargin < 3, opts = struct(); end
veh = getfield_or(opts, 'veh', []); if isempty(veh), veh = build_vehicle(car); end
if isempty(car), car = veh.car; end                 % the car argument wins (2026-10-05 review: a thermal / compliance / damper edit on car was dropped when opts.veh was passed)
M = getfield_or(opts, 'M', []); if isempty(M), M = transientBuildModel(car, veh); M.useMex = transientMexOk(M); end
% 15 Nov 2026: car.transient.mmmDiff (default true) - the speed-holding force goes through the diff (mmdDiffYawMoment);
% false = the free-rolling MMM of the frozen legacy scorer. Carried on M for steadyStateTurn, which strips it.
M.mmmDiff = logical(getfield_or(getfield_or(car, 'transient', struct()), 'mmmDiff', true));
M.ssCore = logical(getfield_or(getfield_or(car, 'transient', struct()), 'ssMex', true));   % 16 Nov 2026: compiled solve
% 15 Nov 2026: car.transient.trimRobust (default true) - the trim-limit search survives an isolated unconverged trim
% (it used to stop at the first one: MR002G 20 m/s 1.538 instead of ~1.7 g at muY x 1.00, and 1.352 on the grid at
% 0.95 - the jagged objective behind the bar-search jumps and the apparent low-grip 'cliff'). false = the frozen legacy
% behaviour (fsScoreCar 'legacy' and tests/baseline/legacy_chain set it). Ledger L-S5-trimRobust. Not carried on M.
robust = logical(getfield_or(getfield_or(car, 'transient', struct()), 'trimRobust', true));
% (constrained MMM: steadyStateTurn.m holds the speed with an unmodelled
% force - no engine torque, drag or rolling resistance in the balance)
% default grids: the steer range follows the speed so the trimmed limit is
% inside the map at low speed too (Ackermann steer for 2 g at V, +25 %)
dmax = min(40, max(12, ceil(1.25 * rad2deg(M.L * 2 * M.g / V^2))));
% opts.trimSolve (5 Nov 2026, MR002F): the trimmed limit by DIRECT trim solves instead of grid interpolation. The
% one-sided calibration grid (14 x 13) was not converged: MR002E 1.700 g / MR002F r21 1.591 g on it, 1.515 / 1.506 g on a
% 25 x 30 grid - corner comparisons were ranked on grid noise (-37 FS pts for r21). For each steer delta the N = 0 sideslip
% on the branch through the origin is found by root-finding (continuation from delta = 0), and the trimmed |ay| is
% maximised over delta (1 deg scan + golden-section refine). Returns ayMaxTrim_g, limitPoint, stabilityIndexAtLimit.
% 15 Nov 2026 (decision: user, option A; ledger L-S5-trimBand): car.transient.trimMethod 'band' (default) | 'scan'.
% 'scan' = trimLimitDirect (exact N = 0 roots, continuation in delta). Near the limit MR002G's N(beta) GRAZES zero over a
% plateau (all four tyres near peak together): a few N m decide whether trim roots exist there, so neighbouring bar
% pairs read 1.62 / 1.44 / 1.57 g, and the trimRobust fallback could land on a drift state at beta ~ +-11 deg
% (tests/results/s6_trimprobe.txt) - the source of the ~20-pt score jumps. 'band' = trimLimitBand: a state counts as
% trimmed when |CN| = |N| / (m g L) <= car.transient.trimTolCN (default 0.01: 1 % of the yaw-moment scale Milliken's
% diagrams are drawn in; ~48 N m on MR002G, about the residual moment a driver trims out with a small steer / throttle
% correction at the limit), within |beta| <= 8 deg (car.transient.trimBetaMax_deg: no drift states). A knife edge
% becomes a slope: the limit moves continuously with the setup.
tr = getfield_or(car, 'transient', struct());
method = lower(char(getfield_or(tr, 'trimMethod', 'band')));
if getfield_or(opts, 'trimSolve', false)
    dS = getfield_or(opts, 'dmax', max(dmax, 20)); sd = getfield_or(opts, 'side', -1);
    if strcmp(method, 'band')
        mmd = trimLimitBand(M, V, dS, sd, getfield_or(tr, 'trimTolCN', 0.01), getfield_or(tr, 'trimBetaMax_deg', 8));
    else
        mmd = trimLimitDirect(M, V, dS, sd, robust);
    end
    return
end
betaG = getfield_or(opts, 'beta_deg', -10:1:10);
deltaG = getfield_or(opts, 'delta_deg', (-12:12) * (dmax / 12));
nB = numel(betaG); nD = numel(deltaG);
ay = zeros(nB, nD); N = zeros(nB, nD);
qCol = [];                                                % warm start: sweep beta within each delta column
for iD = 1:nD
    q = qCol;
    for iB = 1:nB
        [ay(iB, iD), N(iB, iD), ~, ~, q, ok] = steadyStateTurn(M, V, deg2rad(betaG(iB)), deg2rad(deltaG(iD)), q);
        if ~ok, ay(iB, iD) = NaN; N(iB, iD) = NaN; q = []; end
        if iB == 1, qCol = q; end
    end
end
mmd = struct('V', V, 'beta_deg', betaG, 'delta_deg', deltaG, 'ay_g', ay / M.g, 'N', N, ...
    'CN', N / (M.m * M.g * M.L));
% trimmed (N = 0) points along each constant-delta line, tracked by
% continuation from the origin: a constant-delta line can cross N = 0 more
% than once (the second crossing at large |beta| is the four-wheel-drift
% equilibrium), so each step outward from delta = 0 takes the crossing
% nearest the previous trim's beta and stops where the line no longer trims
trimAy = nan(1, nD); trimBeta = nan(1, nD); dNdb = nan(1, nD);
j0 = find(deltaG == 0, 1); if isempty(j0), [~, j0] = min(abs(deltaG)); end
for dir = [1 -1]
    bPrev = 0; miss = 0;
    if dir == 1, order = j0:nD; else, order = j0:-1:1; end
    for iD = order
        n = N(:, iD); a = ay(:, iD); bG = betaG(:);
        if robust                                        % sign changes between FINITE neighbours (bridge NaN gaps)
            fin = find(isfinite(n) & isfinite(a)); n = n(fin); a = a(fin); bG = bG(fin);
        end
        ks = find(n(1:end-1) .* n(2:end) <= 0 & isfinite(n(1:end-1)) & isfinite(n(2:end)));
        if isempty(ks)
            if robust && miss < 2, miss = miss + 1; continue, end    % step over a line without a trim
            break
        end
        miss = 0;
        bc = zeros(size(ks)); ac = bc; sl = bc;
        for m = 1:numel(ks)
            k = ks(m); f = n(k) / (n(k) - n(k+1));
            bc(m) = bG(k) + f * (bG(k+1) - bG(k)); ac(m) = a(k) + f * (a(k+1) - a(k));
            sl(m) = (n(k+1) - n(k)) / (bG(k+1) - bG(k));
        end
        [~, m] = min(abs(bc - bPrev));                   % stay on the branch that passes through the origin
        trimAy(iD) = ac(m); trimBeta(iD) = bc(m); dNdb(iD) = sl(m); bPrev = bc(m);
    end
end
mmd.trim = struct('delta_deg', deltaG, 'ay_g', trimAy / M.g, 'beta_deg', trimBeta, 'dNdbeta', dNdb);
[mmd.ayMaxTrim_g, iMax] = max(abs(trimAy) / M.g);
% stability at the trimmed limit: dN/dbeta evaluated AT the trim point
% (central difference, independent of the grid spacing)
if isfinite(trimBeta(iMax))
    bL = deg2rad(trimBeta(iMax)); dL = deg2rad(deltaG(iMax)); hb = deg2rad(0.1);
    [~, Np] = steadyStateTurn(M, V, bL + hb, dL); [~, Nm] = steadyStateTurn(M, V, bL - hb, dL);
    mmd.stabilityIndexAtLimit = (Np - Nm) / 0.2;
else
    mmd.stabilityIndexAtLimit = NaN;
end
mmd.limitPoint = struct('delta_deg', deltaG(iMax), 'beta_deg', trimBeta(iMax));
% origin derivatives by central differences on dedicated points (independent of the grids)
hb = deg2rad(0.25); hd = deg2rad(0.25);
[~, Np, ~, ~, ~, okP] = steadyStateTurn(M, V, hb, 0); [~, Nm, ~, ~, ~, okM] = steadyStateTurn(M, V, -hb, 0);
mmd.stabilityMoment_NmPerDeg = (Np - Nm) / 0.5;
if ~(okP && okM), mmd.stabilityMoment_NmPerDeg = NaN; end           % an unconverged origin point is not a derivative (2026-10-05)
[~, Np, ~, ~, ~, okP] = steadyStateTurn(M, V, 0, hd); [~, Nm, ~, ~, ~, okM] = steadyStateTurn(M, V, 0, -hd);
mmd.controlMoment_NmPerDeg = (Np - Nm) / 0.5;
if ~(okP && okM), mmd.controlMoment_NmPerDeg = NaN; end
% understeer gradient: delta = L/R + K*ay -> K = d(delta - L*ay/V^2)/d(ay).
% Fitted on dedicated trims at small steer (independent of the grid): the
% steer that trims the car at 0.1 ... 0.5 g of the trimmed limit
ayT = (0.1:0.1:0.5) * min(max(mmd.ayMaxTrim_g, 1.0), 1.5) * M.g;
dT = nan(size(ayT));
for k = 1:numel(ayT)
    dT(k) = trimSteer(M, V, ayT(k));
end
ok = isfinite(dT);
if nnz(ok) >= 3
    p = polyfit(ayT(ok) / M.g, rad2deg(dT(ok) - M.L * ayT(ok) / V^2), 1);
    mmd.understeerGradient_degPerG = p(1);
else
    mmd.understeerGradient_degPerG = NaN;
end
mmd.usFit = struct('ay_g', ayT / M.g, 'delta_deg', rad2deg(dT), 'ackermann_deg', rad2deg(M.L * ayT / V^2));
end

function mmd = trimLimitDirect(M, V, dmax, side, robust)
if nargin < 5, robust = false; end
% side = -1: right turns (delta < 0, the one-sided convention), +1 left. Continuation in |delta| from 0 in 1 deg steps;
% stop when no trim exists on the origin branch or |ay| has fallen 3 % below the best; then refine the best bracket.
state = struct('bPrev', 0);
function [a, b] = trimAt(dDeg, bGuess, bPred)
    a = NaN; b = NaN; dl = deg2rad(side * dDeg);
    Nf = @(bd) Nonly(M, V, deg2rad(bd), dl);
    % bracket outward from the guess in 0.25 deg steps on both sides (to +-8 deg), comparing each side with its own last
    % finite value so an unconverged point (NaN) neither ends the search nor fakes a sign change
    lo = NaN; hi = NaN; f0 = Nf(bGuess); bU = bGuess; fU = f0; bD = bGuess; fD = f0;
    for h = 0.25:0.25:8
        fp = Nf(bGuess + h);
        if isfinite(fp)
            if isfinite(fU) && sign(fp) ~= sign(fU), lo = bU; hi = bGuess + h; break, end
            bU = bGuess + h; fU = fp;
        end
        fm = Nf(bGuess - h);
        if isfinite(fm)
            if isfinite(fD) && sign(fm) ~= sign(fD), lo = bGuess - h; hi = bD; break, end
            bD = bGuess - h; fD = fm;
        end
    end
    if ~isfinite(lo) && robust && nargin > 2 && isfinite(bPred)
        % fallback (trimRobust): sweep sideslip +-15 deg around the guess, take the crossing nearest the extrapolated branch
        bb = bGuess + (-15:0.5:15); ff = arrayfun(Nf, bb); fin = find(isfinite(ff));
        kk = find(sign(ff(fin(1:end - 1))) ~= sign(ff(fin(2:end))));
        if ~isempty(kk)
            mid = (bb(fin(kk)) + bb(fin(kk + 1))) / 2; [~, j] = min(abs(mid - bPred));
            lo = bb(fin(kk(j))); hi = bb(fin(kk(j) + 1));
        end
    end
    if ~isfinite(lo), return, end
    try, b = fzero(Nf, [lo hi], optimset('TolX', 1e-3)); catch, return, end
    [ay, ~, ~, ~, ~, ok] = steadyStateTurn(M, V, deg2rad(b), dl);
    if ok, a = abs(ay) / M.g; else, b = NaN; end
end
ds = 1:1:ceil(dmax); A = nan(size(ds)); B = nan(size(ds)); bg = 0; best = 0; miss = 0;
for i = 1:numel(ds)
    if robust
        ok = find(isfinite(B(1:i - 1)), 2, 'last');      % extrapolate the branch for the fallback's choice of crossing
        if numel(ok) == 2, bp = B(ok(2)) + (B(ok(2)) - B(ok(1))) * (i - ok(2)) / (ok(2) - ok(1)); else, bp = bg; end
        [A(i), B(i)] = trimAt(ds(i), bg, bp);
        if ~isfinite(A(i))
            miss = miss + 1; if miss > 2, break, end      % an isolated failed trim no longer ends the scan
            continue
        end
        miss = 0;
    else
        [A(i), B(i)] = trimAt(ds(i), bg);
        if ~isfinite(A(i)), break, end
    end
    bg = B(i);
    if A(i) > best, best = A(i); elseif A(i) < 0.97 * best, break, end
end
[aBest, iB] = max(A);
if isempty(aBest) || ~isfinite(aBest)
    mmd = struct('V', V, 'ayMaxTrim_g', NaN, 'limitPoint', struct('delta_deg', NaN, 'beta_deg', NaN), 'stabilityIndexAtLimit', NaN, 'method', 'trimSolve'); return
end
% golden-section refine of |ay_trim(delta)| on the bracket around the best scan point
lo = ds(max(iB - 1, 1)); hi = ds(min(iB + 1, numel(ds))); bRef = B(iB);
g = @(dd) -trimOrNaN(dd);
function v = trimOrNaN(dd)
    [v, bb] = trimAt(dd, bRef); if ~isfinite(v), v = 0; else, bRef = bb; end
end
if hi > lo
    [dOpt, fOpt] = fminbnd(g, lo, hi, optimset('TolX', 0.05));
    if -fOpt > aBest, aBest = -fOpt; dBest = dOpt; else, dBest = ds(iB); end
else
    dBest = ds(iB);
end
[aF, bF] = trimAt(dBest, bRef); if isfinite(aF), aBest = max(aBest, aF); else, bF = B(iB); end
hb = deg2rad(0.1); dl = deg2rad(side * dBest);
[~, Np] = steadyStateTurn(M, V, deg2rad(bF) + hb, dl); [~, Nm] = steadyStateTurn(M, V, deg2rad(bF) - hb, dl);
mmd = struct('V', V, 'ayMaxTrim_g', aBest, 'limitPoint', struct('delta_deg', side * dBest, 'beta_deg', bF), ...
    'stabilityIndexAtLimit', (Np - Nm) / 0.2, 'scan', struct('delta_deg', side * ds, 'ay_g', A, 'beta_deg', B), 'method', 'trimSolve');
end

function N = Nonly(M, V, b, d)
[~, N, ~, ~, ~, ok] = steadyStateTurn(M, V, b, d);
if ~ok, N = NaN; end
end

function mmd = trimLimitBand(M, V, dmax, side, tolCN, betaMax)
% the trimmed limit with a trim BAND (see the header note at the trimMethod switch): the largest |ay| over the states
% with |N| <= Ntol, -1 <= beta <= betaMax (sideslip into the turn) and 0 <= |delta| <= dmax. Each steer column samples
% N(beta), ay(beta) on a 0.5 deg grid (warm-started along beta); the band points are the samples inside the band plus
% the band edges |N| = Ntol and the N = 0 crossings located by linear interpolation between samples, so the column
% maximum moves continuously with the car. Columns run in 1 deg steps from 1 deg and stop once the column maximum has
% fallen 3 % below the best (or after three empty columns past it); a golden-section search on the steer with a 0.25 deg
% sideslip grid around the best state refines it. Why GLOBAL in the window and not a branch followed from the origin:
% MR002G's limit sits on a near-neutral plateau whose branch structure (folds, a gap, the next segment at larger
% sideslip) changes with a few N m of yaw moment, so any branch-following rule inherits the knife edge
% (s6_trimprobe.txt; the 'nearest-state' variant still read 1.45 / 1.64 g on neighbouring bars). Ntol = tolCN x m g L.
Ntol = tolCN * M.m * M.g * M.L;
sg = -side;                                     % sideslip sign into the turn (right turns, side -1: beta > 0)
ds = 1:1:ceil(dmax); A = nan(size(ds)); Bt = A; best = 0; empty = 0;
for i = 1:numel(ds)
    [A(i), Bt(i)] = column(ds(i), -1, betaMax, 0.5);
    if ~isfinite(A(i)), if best > 0, empty = empty + 1; if empty >= 3, break, end, end, continue, end
    empty = 0;
    if A(i) > best, best = A(i); elseif A(i) < 0.97 * best, break, end
end
[aBest, iB] = max(A);
if isempty(aBest) || ~isfinite(aBest)
    mmd = struct('V', V, 'ayMaxTrim_g', NaN, 'limitPoint', struct('delta_deg', NaN, 'beta_deg', NaN), ...
        'stabilityIndexAtLimit', NaN, 'Ntol_Nm', Ntol, 'method', 'trimBand'); return
end
dBest = ds(iB); bBest = Bt(iB);
loB = max(-1, bBest - 1.5); hiB = min(betaMax, bBest + 1.5);
lo = ds(max(iB - 1, 1)); hi = ds(min(iB + 1, numel(ds)));
[a0, b0] = column(dBest, loB, hiB, 0.25); if isfinite(a0) && a0 > aBest, aBest = a0; bBest = b0; end
if hi > lo
    [dOpt, fOpt] = fminbnd(@(dd) -orZero(column(dd, loB, hiB, 0.25)), lo, hi, optimset('TolX', 0.05));
    if -fOpt > aBest, [aBest, bBest] = column(dOpt, loB, hiB, 0.25); dBest = dOpt; end
end
hb = deg2rad(0.1); dl = deg2rad(side * dBest);
[~, N1] = steadyStateTurn(M, V, sg * deg2rad(bBest) + hb, dl); [~, N2] = steadyStateTurn(M, V, sg * deg2rad(bBest) - hb, dl);
mmd = struct('V', V, 'ayMaxTrim_g', aBest, 'limitPoint', struct('delta_deg', side * dBest, 'beta_deg', sg * bBest), ...
    'stabilityIndexAtLimit', (N1 - N2) / 0.2, 'scan', struct('delta_deg', side * ds, 'ay_g', A, 'beta_deg', sg * Bt), ...
    'Ntol_Nm', Ntol, 'method', 'trimBand');

    function [a, b] = column(dDeg, bLo, bHi, step)
        % largest |ay| among the band points of one steer column; beta here is measured INTO the turn (x sg)
        a = NaN; b = NaN; dl0 = deg2rad(side * dDeg);
        bb = bLo:step:bHi; if bb(end) < bHi, bb(end + 1) = bHi; end
        n = numel(bb); Nv = nan(1, n); Av = Nv; q = [];
        for k = 1:n
            [ay, Nk, ~, ~, q, okk] = steadyStateTurn(M, V, sg * deg2rad(bb(k)), dl0, q);
            if okk, Nv(k) = Nk; Av(k) = abs(ay) / M.g; else, q = []; end
        end
        in = abs(Nv) <= Ntol;
        cand = [bb(in); Av(in)];
        for k = 1:n - 1
            if ~(isfinite(Nv(k)) && isfinite(Nv(k + 1))), continue, end
            for lev = [-Ntol 0 Ntol]
                f1 = Nv(k) - lev; f2 = Nv(k + 1) - lev;
                if f1 ~= f2 && (f1 == 0 || sign(f1) ~= sign(f2))
                    t = f1 / (f1 - f2);
                    cand(:, end + 1) = [bb(k) + t * (bb(k + 1) - bb(k)); Av(k) + t * (Av(k + 1) - Av(k))]; %#ok<AGROW>
                end
            end
        end
        if isempty(cand), return, end
        [a, j] = max(cand(2, :)); b = cand(1, j);
    end
end

function v = orZero(v)
if ~isfinite(v), v = 0; end
end
