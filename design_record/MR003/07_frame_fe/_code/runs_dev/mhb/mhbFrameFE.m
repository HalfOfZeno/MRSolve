function R = mhbFrameFE(FM, sec, LC, opts)
%FRAMEFE Linear 3-D beam finite-element analysis of a frame model (structure/frameMacroModel.m) for a set of load
% cases, with inertia relief (4 Nov 2026, MR004). The workhorse of optimizeFrameMembers.
%
%   R = frameFE(FM, sec, LC)        sec: members x [OD wall] (mm); NaN rows = member removed
%                                   LC : struct array (structure/frameLoadCasesFE.m): .name, .F (nodes x 6: N and N mm)
%   R = frameFE(FM, sec, LC, opts)  opts.nodeMass (nodes x 1, kg; default the tube masses) for inertia relief,
%                                   opts.torsion (default true) also returns the torsional stiffness
%   R.ok          false when the structure is a mechanism (singular stiffness)
%   R.elForce     elements x 12 x cases: local end forces (N, N mm) - [N1 Vy1 Vz1 T1 My1 Mz1, N2 ...]
%   R.tension     elements x cases: axial force, tension + (N)
%   R.bending     elements x cases: max end bending moment magnitude (N mm); R.torque (N mm)
%   R.K_NmPerDeg  torsional stiffness (front pickups twisted against the rear pickups, as frameTorsionFE)
%   R.mass_kg     tube mass; R.memberMass_kg (members x 1)
% MODEL. 12-DOF Euler-Bernoulli frame elements, rigid welded joints, E 200 GPa, G 77 GPa (FS T 3.2.4 / F.3.4.2).
% Inertia relief: the load cases are the suspension's pickup loads at one instant; the car is not held anywhere, it
% ACCELERATES. The rigid-body acceleration (a, alpha) that balances the applied loads is solved from the lumped masses
% and its d'Alembert forces -m(a + alpha x r) are applied at the nodes, so the 3-2-1 support carries ~0 and the member
% forces are the real internal forces (Przemieniecki, the standard aerospace / automotive free-body FE practice).
if nargin < 4 || isempty(opts), opts = struct(); end
X = FM.X; E = FM.E; nN = size(X, 1); nE = size(E, 1);
Em = 200e3; Gm = 77e3; rho = 7.85e-6;
m = FM.elMember; isEng = strcmp(FM.members.role(m), 'engine');
D = sec(m, 1); t = sec(m, 2); D(isEng) = 60; t(isEng) = 6;              % the crankcase tie: stiff, massless
alive = isfinite(D) & isfinite(t) & D > 0;
d = D - 2 * t; A = pi / 4 * (D.^2 - d.^2); I = pi / 64 * (D.^4 - d.^4); J = 2 * I; I = I * getfield_or(opts, 'Iscale', 1); J = 2 * I;   % frame2 shadow (17 Nov): truss-mode screen (bending / torsion stiffness scaled; stresses use the true section)
Lel = vecnorm(X(E(:, 2), :) - X(E(:, 1), :), 2, 2);
elMass = rho * A .* Lel; elMass(isEng | ~alive) = 0;
R.memberMass_kg = accumarray(m, elMass, [height(FM.members) 1]);
R.mass_kg = sum(elMass);
% ---- assembly ----
ii = zeros(144 * nE, 1); jj = ii; vv = ii; ke = cell(nE, 1); Tr = ke; p = 0;
for e = find(alive)'
    [k, Rt] = beamK(X(E(e, 1), :), X(E(e, 2), :), A(e), I(e), J(e), Em, Gm);
    dofs = [6 * E(e, 1) - 5 : 6 * E(e, 1), 6 * E(e, 2) - 5 : 6 * E(e, 2)];
    if isfield(opts, 'release') && numel(opts.release) >= e && ~isempty(opts.release{e}), Cr = opts.release{e}; k = k - k * Cr * ((Cr' * k * Cr) \ (Cr' * k)); k = (k + k') / 2; end   % mhb: end release by static condensation
    kg = Rt' * k * Rt; [a, b] = ndgrid(dofs, dofs);
    ii(p + 1:p + 144) = a(:); jj(p + 1:p + 144) = b(:); vv(p + 1:p + 144) = kg(:); p = p + 144;
    ke{e} = k; Tr{e} = Rt;
end
K = sparse(ii(1:p), jj(1:p), vv(1:p), 6 * nN, 6 * nN);
used = false(nN, 1); used(E(alive, :)) = true;
% ---- supports: statically determinate 3-2-1 on three far-apart nodes ----
st = getfield_or(FM, 'stations', struct());
if isfield(st, 'BB') && isfield(st, 'PB')
    nn = @(p) nearestUsed(X, used, p);
    n1 = nn(st.BB); n2 = nn(st.PB); n3 = nn(st.PB .* [1 -1 1]);                 % bulkhead bottom L, rear post bottom L / R
else
    Xu = X; Xu(~used, :) = NaN; [~, n1] = min(Xu(:, 1)); [~, n2] = max(Xu(:, 1) + 1e-3 * Xu(:, 2)); [~, n3] = max(Xu(:, 1) - 1e-3 * Xu(:, 2));
end
fix = [6 * n1 - [5 4 3], 6 * n2 - [4 3], 6 * n3 - 3];
deadDof = reshape((6 * find(~used) - [5 4 3 2 1 0])', [], 1);
free = setdiff(1:6 * nN, [fix(:); deadDof]);
[Lc, flag] = chol(K(free, free), 'lower');
R.ok = flag == 0;
if ~R.ok
    R.K_NmPerDeg = NaN; R.tension = []; R.bending = []; R.torque = []; R.elForce = []; R.debugK = K; R.debugFree = free;
    R.alive = alive; R.isEngine = isEng; R.A = A; R.I = I; R.D = D; R.t = t; R.L = Lel; R.residual = []; return
end
solve = @(f) Lc' \ (Lc \ f);
% ---- inertia relief masses ----
mN = getfield_or(opts, 'nodeMass', []);
if isempty(mN), mN = accumarray([E(:, 1); E(:, 2)], [elMass; elMass] / 2, [nN 1]); end
% masses on nodes no live tube reaches any more (a member removed by the topology step): move them to the nearest live
% node, or the supports would carry their inertia (4 Nov 2026 review)
for n = find(~used(:) & mN(:) > 0).', j = nearestUsed(X, used, X(n, :)); mN(j) = mN(j) + mN(n); mN(n) = 0; end
% ---- load cases ----
nC = numel(LC); R.elForce = zeros(nE, 12, nC); R.tension = zeros(nE, nC); R.bending = zeros(nE, nC); R.torque = zeros(nE, nC);
R.residual = zeros(nC, 1); R.residualRel = zeros(nC, 1); R.caseNames = {LC.name};
for c = 1:nC
    F = LC(c).F;
    F = F + inertiaRelief(F, X, mN);
    f = reshape(F', [], 1); u = zeros(6 * nN, 1); u(free) = solve(f(free));
    R.residual(c) = norm(K(fix, :) * u - f(fix));                           % what the supports carry (should be ~0)
    R.residualRel(c) = R.residual(c) / max(norm(f(1:6:end)) + norm(f(2:6:end)) + norm(f(3:6:end)), 1);
    for e = find(alive)'
        dofs = [6 * E(e, 1) - 5 : 6 * E(e, 1), 6 * E(e, 2) - 5 : 6 * E(e, 2)];
        fl = ke{e} * (Tr{e} * u(dofs));
        R.elForce(e, :, c) = fl'; R.tension(e, c) = fl(7);
        R.bending(e, c) = max(hypot(fl(5), fl(6)), hypot(fl(11), fl(12))); R.torque(e, c) = abs(fl(10));
    end
end
if nC > 0 && max(R.residualRel) > 1e-3, warning('frameFE:residual', 'supports carry up to %.2g of the applied force (inertia relief incomplete)', max(R.residualRel)); end
R.A = A; R.I = I; R.D = D; R.t = t; R.L = Lel; R.alive = alive; R.isEngine = isEng;
R.Lb = bucklingLengths(E, Lel, m, alive, nN);   % Euler length between brace points (4 Nov 2026 review)
% ---- torsional stiffness: vertical couple on the front pickups, rear pickups held vertically ----
if getfield_or(opts, 'torsion', true)
    % opts.torsionMode 'freefree' (default, 4 Nov 2026 review): equal and opposite vertical couples on the front and the rear
    % pickups, statically determinate restraint, twist = front minus rear rotation; 'rearPickups' (the old test): all
    % eight rear pickups held vertically - it over-constrains the rear bay's warping (+27..37 % K on MR004)
    [R.K_NmPerDeg, ut] = torsionK(FM, K, X, used, getfield_or(opts, 'torsionMode', 'freefree'));
    R.torsionEnergy = zeros(nE, 1);
    for e = find(alive)'
        dofs = [6 * E(e, 1) - 5 : 6 * E(e, 1), 6 * E(e, 2) - 5 : 6 * E(e, 2)]; ul = Tr{e} * ut(dofs);
        R.torsionEnergy(e) = 0.5 * ul' * ke{e} * ul;
    end
end
end

% ---------------------------------------------------------------------------------------------------------------------
function Lb = bucklingLengths(E, Lel, em, alive, nN)
% Euler length of each element = the length of its member's run between BRACE POINTS - joints where another alive member
% attaches. A node that only splits a member (a load-point tab foot, a hoop-arc vertex) braces nothing, so the elements on
% either side of it buckle as one length (4 Nov 2026 review: the element length overstated the capacity of a post with a
% pickup foot mid-height up to 4x).
Lb = Lel(:); ea = find(alive(:));
if isempty(ea), return, end
P = unique([E(ea, 1) em(ea); E(ea, 2) em(ea)], 'rows');
nm = accumarray(P(:, 1), 1, [nN 1]);                 % distinct alive members at each node
s = zeros(0, 1); t = s;
for n = find(nm == 1)'
    es = ea(any(E(ea, :) == n, 2));
    if numel(es) == 2, s(end + 1, 1) = es(1); t(end + 1, 1) = es(2); end %#ok<AGROW>
end
G = graph(s, t, [], numel(Lel)); bins = conncomp(G);
tot = accumarray(bins(:), Lel(:) .* alive(:));
Lb(ea) = tot(bins(ea));
end

function j = nearestUsed(X, used, p)
d = vecnorm(X - p, 2, 2); d(~used) = inf; [~, j] = min(d);
end

function Fi = inertiaRelief(F, X, mN)
% d'Alembert forces of the rigid-body acceleration that balances the applied nodal loads F (n x 6, N and N mm)
r = X / 1000; M = sum(mN); c = sum(mN .* r, 1);
Ft = sum(F(:, 1:3), 1); Mt = sum(cross(r, F(:, 1:3), 2), 1) + sum(F(:, 4:6), 1) / 1000;
Jp = zeros(3);
for i = find(mN > 0)', ri = r(i, :); Jp = Jp + mN(i) * ((ri * ri') * eye(3) - ri' * ri); end
sk = @(v) [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
A = [M * eye(3), -sk(c); sk(c), Jp];
q = A \ [Ft'; Mt']; a = q(1:3)'; al = q(4:6)';
acc = a + cross(repmat(al, size(r, 1), 1), r, 2);
Fi = [-mN .* acc, zeros(size(F, 1), 3)];
end

function [Kt, u] = torsionK(FM, K, X, used, mode)
if nargin < 5, mode = 'rearPickups'; end
if strcmp(mode, 'freefree'), [Kt, u] = torsionFreeFree(FM, K, X, used); return, end
ln = FM.loadNode; nN = size(X, 1);
fr = {'FLFAI', 'FUFAI', 'FLRAI', 'FURAI'}; rr = {'RLFAI', 'RUFAI', 'RLRAI', 'RURAI'};
f = zeros(6 * nN, 1); Fn = 1000; yArm = 0; fixd = [];
for k = 1:numel(fr)
    if ~isfield(ln, [fr{k} '_L']), continue, end
    a = ln.([fr{k} '_L']); b = ln.([fr{k} '_R']);
    f(6 * a - 3) = f(6 * a - 3) + Fn; f(6 * b - 3) = f(6 * b - 3) - Fn; yArm = yArm + X(a, 2) - X(b, 2);
end
for k = 1:numel(rr)
    if ~isfield(ln, [rr{k} '_L']), continue, end
    fixd = [fixd, 6 * ln.([rr{k} '_L']) - 3, 6 * ln.([rr{k} '_R']) - 3]; %#ok<AGROW>
end
ra = ln.RLFAI_L; rb = ln.RLFAI_R;
fixd = unique([fixd, 6 * ra - [5 4], 6 * rb - 5]);
deadDof = reshape((6 * find(~used) - [5 4 3 2 1 0])', [], 1);
free = setdiff(1:6 * nN, [fixd(:); deadDof]);
u = zeros(6 * nN, 1); u(free) = K(free, free) \ f(free);
th = 0; n = 0;
for k = 1:numel(fr)
    if ~isfield(ln, [fr{k} '_L']), continue, end
    a = ln.([fr{k} '_L']); b = ln.([fr{k} '_R']);
    th = th + (u(6 * a - 3) - u(6 * b - 3)) / (X(a, 2) - X(b, 2)); n = n + 1;
end
th = th / n; Tq = Fn * yArm / 1000;
Kt = Tq / rad2deg(th);
end

function [Kt, u] = torsionFreeFree(FM, K, X, used)
% self-equilibrated torsion: +T on the front pickups (vertical couple L / R), -T on the rear pickups; 3-2-1 restraint;
% K = T / (theta_front - theta_rear), theta from the L / R vertical displacement difference of each pickup pair
ln = FM.loadNode; nN = size(X, 1);
fr = {'FLFAI', 'FUFAI', 'FLRAI', 'FURAI'}; rr = {'RLFAI', 'RUFAI', 'RLRAI', 'RURAI'};
f = zeros(6 * nN, 1); Fn = 1000;
pairs = @(names) names(cellfun(@(n) isfield(ln, [n '_L']) && isfield(ln, [n '_R']), names));
fr = pairs(fr); rr = pairs(rr);
armF = 0; for k = 1:numel(fr), a = ln.([fr{k} '_L']); b = ln.([fr{k} '_R']); armF = armF + X(a, 2) - X(b, 2); end
armR = 0; for k = 1:numel(rr), a = ln.([rr{k} '_L']); b = ln.([rr{k} '_R']); armR = armR + X(a, 2) - X(b, 2); end
Tq = Fn * armF / 1000; FnR = Tq * 1000 / armR;                       % the rear couple balances the front one exactly
for k = 1:numel(fr), a = ln.([fr{k} '_L']); b = ln.([fr{k} '_R']); f(6 * a - 3) = f(6 * a - 3) + Fn; f(6 * b - 3) = f(6 * b - 3) - Fn; end
for k = 1:numel(rr), a = ln.([rr{k} '_L']); b = ln.([rr{k} '_R']); f(6 * a - 3) = f(6 * a - 3) - FnR; f(6 * b - 3) = f(6 * b - 3) + FnR; end
st = getfield_or(FM, 'stations', struct());
nn = @(p) nearestUsed(X, used, p);
if isfield(st, 'BB') && isfield(st, 'PB'), n1 = nn(st.BB); n2 = nn(st.PB); n3 = nn(st.PB .* [1 -1 1]);
else, n1 = ln.([fr{1} '_L']); n2 = ln.([rr{1} '_L']); n3 = ln.([rr{1} '_R']); end
fixd = [6 * n1 - [5 4 3], 6 * n2 - [4 3], 6 * n3 - 3];
deadDof = reshape((6 * find(~used) - [5 4 3 2 1 0])', [], 1);
free = setdiff(1:6 * nN, [fixd(:); deadDof]);
u = zeros(6 * nN, 1); u(free) = K(free, free) \ f(free);
th = @(names) mean(cellfun(@(n) (u(6 * ln.([n '_L']) - 3) - u(6 * ln.([n '_R']) - 3)) / (X(ln.([n '_L']), 2) - X(ln.([n '_R']), 2)), names));
Kt = Tq / rad2deg(th(fr) - th(rr));
end

function [k, R] = beamK(a, b, A, I, J, E, G)
L = norm(b - a); ex = (b - a) / L;
ref = [0 0 1]; if abs(ex * ref') > 0.9, ref = [0 1 0]; end
ey = cross(ref, ex); ey = ey / norm(ey); ez = cross(ex, ey);
lam = [ex; ey; ez]; R = blkdiag(lam, lam, lam, lam);
k = zeros(12);
% Timoshenko bending terms (shear deformation, thin round tube kappa = 0.5): identical to Euler-Bernoulli for long
% members, and they keep the very short stubs between nearby joints (a lateral landing near a hoop-bend vertex) from
% blowing up the stiffness matrix's conditioning
ph = 0 * 12 * E * I / (0.5 * G * A * L^2);   % Euler-Bernoulli (Timoshenko term off: frameMacroModel merges joints < 6 mm apart instead)
EA = E * A / L; GJ = G * J / L; a1 = 12 * E * I / (L^3 * (1 + ph)); a2 = 6 * E * I / (L^2 * (1 + ph));
a3 = (4 + ph) * E * I / (L * (1 + ph)); a4 = (2 - ph) * E * I / (L * (1 + ph));
k([1 7], [1 7]) = EA * [1 -1; -1 1]; k([4 10], [4 10]) = GJ * [1 -1; -1 1];
idx = [2 6 8 12]; k(idx, idx) = [a1 a2 -a1 a2; a2 a3 -a2 a4; -a1 -a2 a1 -a2; a2 a4 -a2 a3];
idx = [3 5 9 11]; k(idx, idx) = [a1 -a2 -a1 -a2; -a2 a3 a2 a4; -a1 a2 a1 a2; -a2 a4 a2 a3];
end

