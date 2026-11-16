function R = bfeSolveStatic(F, cases, opts)
%BFESOLVESTATIC Member forces and stresses of a built frame (bfeBuild) under static load cases (16 Nov 2026: the Step 7b
% strength screen on the rebuilt beam FE; user: "How can we work around the strength sizing and fatigue considerations
% time requirement?" -> a few governing static cases on the beam model + a weld-detail stress-range screen).
%
%   R = bfeSolveStatic(F, cases)
%   R = bfeSolveStatic(F, cases, opts)
%   cases(k).name
%   cases(k).loads   m x 7 rows [node index, Fx Fy Fz (N), Mx My Mz (N mm)] in the car frame (X rear, Y left, Z up, mm)
%   opts.masses      n x 1 node masses (kg). Given: INERTIA RELIEF - the rigid-body acceleration that balances the loads
%                    is found from the mass distribution and its d'Alembert forces are added (the car accelerating under
%                    the suspension loads, as it does). Empty (default): the loads must already be self-equilibrated.
%   opts.E, opts.nu  200e3 N/mm^2, 0.3 (FS T 3.2.4)
%   opts.allow       allowable von Mises stress, MPa (default 180: FS T 3.2.4 WELDED steel yield)
%   opts.supports    3 node indices for the 3-2-1 restraints (default: three far-apart nodes; they carry ~0 when the
%                    load set is balanced - R.reactionMax proves it)
% R(k): .name .u (6n) .accel (6 x 1 rigid-body acceleration of the inertia relief, in the load units / kg)
%       .reactionMax (N: ~0 = the restraints add no stiffness) .members table: member, cls, tube, D, t, N (N, + tension),
%       Mmax (N mm, larger end), T (N mm), sigmaAx, sigmaB, tau, sigmaVM (MPa), util (= sigmaVM / allow), sorted by util
%       .maxUtil .worst
%       .elForce (nE x 12): each element's LOCAL end forces in F.E order [N1 V1y V1z T1 M1y M1z N2 V2y V2z T2 M2y M2z]
%       (element 2-end axial = N, + tension), for signed superposition (the fatigue fibres of bfeStrengthScreen)
% Stress at the outer fibre of a round tube, both actions at the same point (conservative): sigma = |N|/A + M (D/2)/I,
% tau = T (D/2)/J + 2 V / A (thin-wall transverse shear peak), sigmaVM = sqrt(sigma^2 + 3 tau^2).
if nargin < 3 || isempty(opts), opts = struct(); end
Em = getf(opts, 'E', 200e3); Gm = Em / (2 * (1 + getf(opts, 'nu', 0.3))); allow = getf(opts, 'allow', 180);
nN = size(F.X, 1); nE = size(F.E, 1); dofN = @(n) 6 * n - 5 : 6 * n;
% ---- assembly (as bfeSolveTorsion) --------------------------------------------------------------------------------
ii = zeros(144 * nE, 1); jj = ii; vv = ii; kl = cell(nE, 1); Tr = kl;
for e = 1:nE
    [kg, kl{e}, Tr{e}] = bfeElement(F.X(F.E(e,1), :), F.X(F.E(e,2), :), F.A(e), F.I(e), F.J(e), Em, Gm);
    dofs = [dofN(F.E(e,1)), dofN(F.E(e,2))]; [c, r] = meshgrid(dofs, dofs);
    ii(144*(e-1)+1 : 144*e) = r(:); jj(144*(e-1)+1 : 144*e) = c(:); vv(144*(e-1)+1 : 144*e) = kg(:);
end
K = sparse(ii, jj, vv, 6 * nN, 6 * nN); K = (K + K') / 2;
% ---- rigid-body modes about the mass centre (or the node centroid) --------------------------------------------------
ms = getf(opts, 'masses', []);
if isempty(ms), x0 = mean(F.X, 1); else, x0 = (ms(:)' * F.X) / sum(ms); end
Phi = zeros(6 * nN, 6);
for n = 1:nN
    d = F.X(n, :) - x0; i = dofN(n);
    Phi(i(1:3), 1:3) = eye(3);
    Phi(i(1:3), 4:6) = [0 d(3) -d(2); -d(3) 0 d(1); d(2) -d(1) 0];   % u = w x d
    Phi(i(4:6), 4:6) = eye(3);
end
% ---- supports: 3-2-1 on three far-apart nodes -----------------------------------------------------------------------
sp = getf(opts, 'supports', []);
if isempty(sp)
    [~, a] = min(F.X(:, 1)); [~, b] = max(F.X(:, 1)); ab = F.X(b, :) - F.X(a, :);
    dl = vecnorm(cross(F.X - F.X(a, :), repmat(ab, nN, 1), 2), 2, 2); [~, c] = max(dl); sp = [a b c];
end
ia = dofN(sp(1)); ib = dofN(sp(2)); ic = dofN(sp(3));
fix = [ia(1:3), ib([2 3]), ic(3)];
free = setdiff(1:6 * nN, fix);
if ~isempty(ms)
    Mt = zeros(6 * nN, 1); for n = 1:nN, Mt(dofN(n) * [1 0 0 0 0 0; 0 1 0 0 0 0; 0 0 1 0 0 0]') = ms(n); end
    MPhi = Mt .* Phi; A6 = Phi' * MPhi;
end
for k = 1:numel(cases)
    f = zeros(6 * nN, 1); L = cases(k).loads;
    for q = 1:size(L, 1), f(dofN(L(q, 1))) = f(dofN(L(q, 1))) + L(q, 2:7)'; end
    acc = zeros(6, 1);
    if ~isempty(ms)
        acc = A6 \ (Phi' * f); f = f - MPhi * acc;                      % d'Alembert: balanced by the inertia forces
    end
    u = zeros(6 * nN, 1); u(free) = K(free, free) \ f(free);
    react = K * u - f;
    Nf = zeros(nE, 1); Mm = Nf; Tq = Nf; Vm = Nf; EF = zeros(nE, 12);
    for e = 1:nE
        fl = kl{e} * (Tr{e} * u([dofN(F.E(e,1)), dofN(F.E(e,2))])); EF(e, :) = fl';
        Nf(e) = fl(7); Tq(e) = abs(fl(10));
        Mm(e) = max(hypot(fl(5), fl(6)), hypot(fl(11), fl(12))); Vm(e) = hypot(fl(8), fl(9));
    end
    c = F.D / 2;
    sAx = abs(Nf) ./ F.A; sB = Mm .* c ./ F.I; tau = Tq .* c ./ F.J + 2 * Vm ./ F.A;
    sVM = sqrt((sAx + sB) .^ 2 + 3 * tau .^ 2);
    T = table(F.lab, F.cls, F.tube, F.D, F.t, Nf, Mm, Tq, sAx, sB, tau, sVM, sVM / allow, ...
        'VariableNames', {'member', 'cls', 'tube', 'D', 't', 'N', 'Mmax', 'T', 'sigmaAx', 'sigmaB', 'tau', 'sigmaVM', 'util'});
    T = sortrows(T, 'util', 'descend');
    R(k) = struct('name', cases(k).name, 'u', u, 'accel', acc, 'reactionMax', max(abs(react(fix))), ...
        'members', T, 'maxUtil', T.util(1), 'worst', T.member{1}, 'elForce', EF); %#ok<AGROW>
end
end

function v = getf(s, f, d), if isfield(s, f), v = s.(f); else, v = d; end, end
