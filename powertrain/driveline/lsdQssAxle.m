function D = lsdQssAxle(xA, xB, FzA, FzB, Fd, V, ay, track, L, sh)
%LSDQSSAXLE Quasi-steady state of a driven axle's differential: traction
% capacity, the left/right force split at a demanded axle force, and the
% yaw moment the split puts on the car (8 Nov 2026, DESIGN.md sec 1.4).
%
% CONTRACT
%   D = lsdQssAxle(xA, xB, FzA, FzB, Fd, V, ay, track, L, sh)
%   xA, xB   : the two driven wheels' peak longitudinal forces [N] (already reduced by the lateral force they carry -
%              the caller's friction ellipse), any common size (or scalars)
%   FzA, FzB : their vertical loads [N] - only used to tell the INNER (lighter) wheel from the outer
%   Fd       : axle force demanded [N] (drive > 0, engine braking < 0)
%   V, ay    : speed [m/s] and lateral acceleration [m/s^2] (|ay| used; the turn radius is V^2/|ay|)
%   track    : the driven axle's track [m]
%   L        : lsdFromDriveline(dl, r) output (Sd, Sc, SdS, ScS, Fpre, FpreS, preloadMax, spool)
%   sh       : lsdSlipShape(tp) (normalised Fx(kappa) curve)
%   D.Fcap   : largest axle force any consistent diff state can deliver [N] (>= 0 where feasible)
%   D.Fin, D.Fout : inner / outer wheel forces at the demand Fd (Fd clipped to Fcap) [N]
%   D.FA, D.FB    : the same, mapped back to the inputs' A / B wheels [N]
%   D.dF     : Fin - Fout [N]
%   D.Mz     : diff yaw moment about the CG [N m], POSITIVE = INTO the turn (oversteer, more drive on the outside
%              wheel); NEGATIVE = out of the turn (understeer, more drive on the inside wheel)
%   D.state  : 0 locked (wheels at one speed), +1 slipping with torque to the INNER wheel, -1 to the OUTER
% MODEL. Each wheel sits on the normalised slip curve g (lsdSlipShape): F_i = x_i g(kappa_i / kappa_peak).
% Kinematics of the turn: at one wheel speed the inner wheel rolls t/R less, so kappa_in = kappa_out + t/R
% (R = V^2/ay). Three admissible states (Guiggiani 2014 sec 3.11.4 / 7.1; Gadola et al. 2021 eq 29-32):
%   locked   : kappa_in = kappa_out + t/R and |Fin - Fout| r <= dT_static(Tin)
%   slipping : |Fin - Fout| r = dT_dynamic(Tin), the extra torque going to the SLOWER shaft; the inner wheel is the
%              slower one when kappa_in < kappa_out + t/R ("+1") and the faster one when it spins up past that ("-1")
% Fcap = the best of the three (grid over the outer wheel's slip, bisection for the "-1" state). The state at Fd is the
% locked one if the lock torque it needs fits within the static capacity, else slipping in the direction the lock
% torque pointed. A straight line (ay = 0) with equal wheels is locked with no torque difference: Fcap = xA + xB.
% Limits: open diff -> 2 min(xA, xB) (Genta 1997 eq 4.31); spool -> locked only (corner-radius penalty, Smith Tune to
% Win ch 13 p 150); legacy TBR -> min(lo + hi, lo (1 + TBR)) when t/R -> 0 (differential_axle_force.m 'lsd').
% Approximations (DESIGN.md sec 1.4): one slip-curve shape for both wheels (at Fz0), no camber / combined-slip
% coupling inside the split (the caller's ellipse already shrank x), steady state (no wheel / engine inertia).
nG = getfield_or(L, 'qssGrid', 161);                   % lsdParams.qssGrid (14 Nov 2026); was a fixed 161
args = {xA, xB, FzA, FzB, Fd, V, ay};
nel = cellfun(@numel, args);
n = max(nel);
sz = size(args{find(nel == n, 1)});
for k = 1:numel(args)
    a = args{k}(:);
    if numel(a) == 1, a = repmat(a, n, 1); elseif numel(a) ~= n, error('lsdQssAxle:size', 'Inputs must be scalars or share one size.'); end
    args{k} = a;
end
[xA, xB, FzA, FzB, Fd, V, ay] = args{:};
if ~(isscalar(track) && track > 0), error('lsdQssAxle:track', 'track must be a positive scalar [m].'); end
innerIsA = FzA <= FzB;                                   % the lighter wheel is the inside one
xi = xB; xo = xA;
xi(innerIsA) = xA(innerIsA); xo(innerIsA) = xB(innerIsA);
xi = max(xi, 0); xo = max(xo, 0);
kpk = sh.kappaPeak;
R = V.^2 ./ max(abs(ay), 1e-9);
du = (track ./ R) / kpk;                                 % kinematic slip offset, normalised by the peak slip
du(abs(ay) < 1e-9) = 0;
% 14 Nov 2026 speed-up: sh.u is a uniform grid (lsdSlipShape: linspace / kappaPeak), so the linear lookup is a direct
% index - the same interpolation as interp1 'linear' to rounding, without its ~30 k input-parsing calls per GGV
g = @(u) slipShapeLookup(u, sh.g(:), sh.u(2) - sh.u(1), numel(sh.u), sh.u(end));
uo = linspace(-1, 1, nG);
u0 = uo + du;                                            % n x nG: inner slip at a common wheel speed
Fo = xo .* g(uo);
FiL = xi .* g(u0);
SL = FiL + Fo; dL = FiL - Fo;
% ---- capacities of the three states ----
okL = abs(dL) <= capT(SL, true) | L.spool > 0.5;
capL = max(where(okL, SL, -Inf), [], 2);
if L.spool > 0.5
    capS = -Inf(n, 1); capF = -Inf(n, 1);
else
    g0 = g(u0);
    FiS = slipSplit(Fo, +1);                             % inner slower: Fi - Fo = dT
    supS = xi .* where(u0 > 1, 1, g0);
    capS = max(where(FiS <= supS + 1e-9, FiS + Fo, -Inf), [], 2);
    % inner faster (spinning up): Fo - Fi = dT; the boundary is found by bisection on the outer slip
    a = -ones(n, 1); b = ones(n, 1);
    hb = hFast(b); ha = hFast(a);
    for it = 1:30                                        % 2^-30 x 2 = 1.9e-9 in normalised slip (was 40)
        mdl = 0.5 * (a + b); hm = hFast(mdl);
        a(hm <= 0) = mdl(hm <= 0); b(hm > 0) = mdl(hm > 0);
    end
    us = a; us(hb <= 0) = 1;
    [~, h2, sumF] = hFast(us);
    capF = where((ha <= 0) & (h2 <= 1e-6 * max(xi, 1)), sumF, -Inf);
end
Fcap = max(max(capL, capS), capF);
% ---- operating point at the demand ----
FdC = min(Fd, Fcap);
[~, im] = max(SL, [], 2);
cols = 1:nG;
asc = cols <= im;                                        % SL rises up to its maximum (unimodal on the grid)
SLa = where(asc, SL, Inf);
j = sum(SLa <= FdC, 2);                                  % last ascending column at or below the demand
inside = j >= 1 & j < im;
dLi = zeros(n, 1);
if any(inside)
    r_ = find(inside); jj = j(r_);
    i1 = sub2ind([n nG], r_, jj); i2 = sub2ind([n nG], r_, jj + 1);
    w = (FdC(r_) - SL(i1)) ./ max(SL(i2) - SL(i1), eps);
    dLi(r_) = dL(i1) + w .* (dL(i2) - dL(i1));
end
above = j >= im; below = j < 1;
iTop = sub2ind([n nG], (1:n)', im); dLtop = dL(iTop); dLbot = dL(:, 1);
state = zeros(n, 1); dF = zeros(n, 1);
if L.spool > 0.5
    dF(inside) = dLi(inside);
    dF(above) = dLtop(above); dF(below) = dLbot(below);
else
    locked = inside & abs(dLi) <= capT(FdC, true);
    dF(locked) = dLi(locked);
    sg = sign(dLi); sg(above) = -1; sg(below) = +1; sg(sg == 0) = 1;
    slip = ~locked;
    dF(slip) = sg(slip) .* capT(FdC(slip), false);
    state(slip) = sg(slip);
end
Fin = 0.5 * (FdC + dF); Fout = 0.5 * (FdC - dF);
FA = Fout; FB = Fin; FA(innerIsA) = Fin(innerIsA); FB(innerIsA) = Fout(innerIsA);
D.Fcap = reshape(Fcap, sz); D.Fin = reshape(Fin, sz); D.Fout = reshape(Fout, sz);
D.FA = reshape(FA, sz); D.FB = reshape(FB, sz);
D.dF = reshape(dF, sz); D.Mz = reshape(-dF * track / 2, sz); D.state = reshape(state, sz);
D.capLocked = reshape(capL, sz); D.capInnerSlower = reshape(capS, sz); D.capInnerFaster = reshape(capF, sz);

    function c = capT(F, static)
        % torque-difference capacity as a wheel FORCE difference at axle force F (lsdLockingTorque / rWheel)
        if static, Sd = L.SdS; Sc = L.ScS; Fp = L.FpreS; else, Sd = L.Sd; Sc = L.Sc; Fp = L.Fpre; end
        ramp = Sd .* max(F, 0) + Sc .* max(-F, 0);
        if L.preloadMax > 0.5, c = max(Fp, ramp); else, c = Fp + ramp; end
    end
    function Fi = slipSplit(Fo_, sgn)
        % inner force when slipping with the dynamic capacity on power; sgn +1: Fi - Fo = dT, -1: Fo - Fi = dT
        S = L.Sd; Fp = L.Fpre;
        if L.preloadMax > 0.5
            Fa = Fo_ .* (1 + sgn * S) ./ max(1 - sgn * S, 1e-9);     % ramp-dominated
            Fb = Fo_ + sgn * Fp;                                      % preload-dominated
            Fi = where(S * abs(Fa + Fo_) >= Fp, Fa, Fb);
        else
            Fi = (Fo_ .* (1 + sgn * S) + sgn * Fp) ./ max(1 - sgn * S, 1e-9);
        end
        if sgn > 0 && S >= 1, Fi = Inf(size(Fo_)); end                % no slipping state on power once S >= 1
    end
    function [h1, h2, s] = hFast(u)
        Fo_ = xo .* g(u);
        Fi_ = slipSplit(Fo_, -1);
        uu = u + du; gg = g(uu);
        sup = xi .* where(uu < 1, 1, gg);
        inf_ = xi .* where(uu < 1, min(gg, sh.gSlide), sh.gSlide);
        h1 = Fi_ - sup; h2 = inf_ - Fi_; s = Fi_ + Fo_;
    end
end

function y = where(c, a, b)
% elementwise c ? a : b with implicit expansion (14 Nov 2026: scalar branches without full temporary arrays)
if isscalar(b), y = repmat(b, size(c)); elseif isequal(size(b), size(c)), y = b; else, y = b + zeros(size(c)); end
if isscalar(a), y(c) = a;
elseif isequal(size(a), size(c)), y(c) = a(c);
else, a = a + zeros(size(c)); y(c) = a(c); end
end

function y = slipShapeLookup(u, gv, h, n, uMax)
% sign(u) .* interp1(u_grid, gv, min(|u|, uMax), 'linear') on the uniform grid u_grid = (0:n-1) h
a = min(abs(u), uMax);
s = a / h; i = min(floor(s), n - 2); f = s - i;
y = sign(u) .* (reshape(gv(i + 1), size(u)) .* (1 - f) + reshape(gv(i + 2), size(u)) .* f);
end
