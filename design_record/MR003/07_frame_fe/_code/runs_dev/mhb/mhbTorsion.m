function R = mhbTorsion(F, opts)
%BFESOLVETORSION Torsional stiffness of a built frame (bfeBuild) by the direct stiffness method, in 8 visible steps.
%   R = bfeSolveTorsion(F)
%   R = bfeSolveTorsion(F, opts)
%     opts.bc       'freefree' (default): a couple on the front pickups reacted by the opposite couple on the rear
%                   pickups; 6 statically determinate restraints only remove rigid-body motion (reactions ~ 0).
%                   'clampedRear': the 16 Nov frameTorsionFE case (rear pickups held vertically) - comparison only
%     opts.torque   N m (default 1000; the answer is linear, so it only scales the displacements)
%     opts.E, opts.nu   200e3 N/mm^2 (FS T 3.2.4), 0.3 -> G = E / (2 (1 + nu))
%     opts.KfKr     [Kf Kr] axle roll stiffnesses, N m/deg -> R.eta (share of bar authority that survives the frame)
%   R.K            N m/deg, energy definition: K = T^2 / (2 U)  (T = torque, U = strain energy)
%   R.Kpair        N m/deg, the old metric: mean over pickup pairs of (front roll - rear roll)
%   R.members      table: member, class, tube, L, share of U, axial / bending / torsion fractions
%   R.mass, R.massByTube, R.reactionMax (N, should be ~0 free-free), R.zeroModes (6 = no mechanism)
if nargin < 2 || isempty(opts), opts = struct(); end
bc = getf(opts, 'bc', 'freefree'); T0 = getf(opts, 'torque', 1000) * 1000;      % N mm
Em = getf(opts, 'E', 200e3); Gm = Em / (2 * (1 + getf(opts, 'nu', 0.3)));
nN = size(F.X, 1); nE = size(F.E, 1); dofN = @(n) 6 * n - 5 : 6 * n;
% STEP 1-3: one element at a time (bfeElement), then STEP 4: ASSEMBLY. Each element's 12x12 block is added into the
% rows/columns of its two nodes. A node's row of K says: the forces the members put on that node per unit motion of
% every node. Summing them is just "the node is in equilibrium with all members attached to it".
ii = zeros(144 * nE, 1); jj = ii; vv = ii; kl = cell(nE, 1); Tr = kl;
for e = 1:nE
    [kg, kl{e}, Tr{e}] = bfeElement(F.X(F.E(e,1), :), F.X(F.E(e,2), :), F.A(e), F.I(e), F.J(e), Em, Gm);
    if isfield(opts, 'release') && numel(opts.release) >= e && ~isempty(opts.release{e}), Cr = opts.release{e}; kl{e} = kl{e} - kl{e} * Cr * ((Cr' * kl{e} * Cr) \ (Cr' * kl{e})); kl{e} = (kl{e} + kl{e}') / 2; kg = Tr{e}' * kl{e} * Tr{e}; end   % mhb: end release
    dofs = [dofN(F.E(e,1)), dofN(F.E(e,2))]; [c, r] = meshgrid(dofs, dofs);
    ii(144*(e-1)+1 : 144*e) = r(:); jj(144*(e-1)+1 : 144*e) = c(:); vv(144*(e-1)+1 : 144*e) = kg(:);
end
K = sparse(ii, jj, vv, 6 * nN, 6 * nN); K = (K + K') / 2;
% STEP 5: LOADS. A vertical couple through each pickup pair: +Fz on the left (+Y) node, -Fz on its mirror. Equal force
% per node (frameTorsionFE's split; the real split depends on the wishbones - see the teaching notes). Rear = opposite.
P = F.M.loads; f = zeros(6 * nN, 1);
fr = couple(F, P.front, +T0); rr = couple(F, P.rear, -T0);
f = f + fr + rr;
% STEP 6: SUPPORTS. A free frame can translate and rotate as a rigid body (6 zero-energy modes), so K is singular.
% 3-2-1 restraints remove exactly those 6 motions and nothing else. With a self-equilibrated load they carry no force,
% which is the proof that they don't stiffen the frame (R.reactionMax).
switch bc
    case 'freefree'
        fix = [dofN(F.id.M1) * [1 0 0 0 0 0; 0 1 0 0 0 0; 0 0 1 0 0 0]', dofN(F.id.M1_) * [1 0 0 0 0 0; 0 0 1 0 0 0]', ...
               dofN(F.id.PB) * [0 0 1 0 0 0]'];
    case 'clampedRear'
        f = fr;                                              % the clamps react the front couple
        fix = [];
        for k = 1:numel(P.rear), fix = [fix, 6*F.id.(P.rear{k}) - 3, 6*F.id.([P.rear{k} '_']) - 3]; end %#ok<AGROW>
        fix = [fix, 6*F.id.PB - [5 4], 6*F.id.PB_ - 5, 6*F.id.M1 - 5];
end
free = setdiff(1:6 * nN, fix);
% STEP 7: SOLVE K u = f on the free DOFs
u = zeros(6 * nN, 1); u(free) = K(free, free) \ f(free);
react = K * u - f; R.reactionMax = max(abs(react(fix)));
% STEP 8: STIFFNESS. Work done by the loads = 2 x strain energy = T (theta_front - theta_rear), so K = T^2 / (2U):
% the roll each couple "sees", weighted exactly as its forces are. Also the old pair-mean metric for comparison.
W = f' * u; U = W / 2;
R.K = T0^2 / W / 1000 * pi / 180;                         % N mm/rad -> N m/deg
R.Kpair = (T0 / 1000) / rad2deg(pairRoll(F, u, P.front) - pairRoll(F, u, P.rear));
if strcmp(bc, 'clampedRear'), R.K = R.Kpair; end           % energy form needs both couples applied
% where the stiffness comes from: strain energy per member, split by action (exact: the local k is block-diagonal)
Ua = zeros(nE, 1); Ub = Ua; Ut = Ua;
ia = [1 7]; it = [4 10]; ib = [2 3 5 6 8 9 11 12];
for e = 1:nE
    ul = Tr{e} * u([dofN(F.E(e,1)), dofN(F.E(e,2))]); k = kl{e};
    Ua(e) = 0.5 * ul(ia)' * k(ia, ia) * ul(ia); Ut(e) = 0.5 * ul(it)' * k(it, it) * ul(it); Ub(e) = 0.5 * ul(ib)' * k(ib, ib) * ul(ib);
end
Ue = Ua + Ub + Ut;
R.members = table(F.lab, F.cls, F.tube, round(F.L), Ue / sum(Ue), Ua ./ max(Ue, eps), Ub ./ max(Ue, eps), Ut ./ max(Ue, eps), ...
    'VariableNames', {'member', 'cls', 'tube', 'L', 'share', 'axial', 'bending', 'torsion'});
R.members = sortrows(R.members, 'share', 'descend');
R.split = [sum(Ua) sum(Ub) sum(Ut)] / sum(Ue);             % [axial bending torsion] of the whole frame
R.energyCheck = sum(Ue) / U;                               % = 1 (energy balance)
rho = 7.85e-6; mE = rho * F.A .* F.L; R.mass = sum(mE);
tb = unique(F.tube); R.massByTube = table(tb, cellfun(@(c) sum(mE(strcmp(F.tube, c))), tb), cellfun(@(c) sum(F.L(strcmp(F.tube, c))) / 1000, tb), ...
    'VariableNames', {'tube', 'kg', 'm'});
ev = eig(full(K)); R.zeroModes = nnz(abs(ev) < 1e-9 * max(abs(ev)));
if isfield(opts, 'KfKr'), h = prod(opts.KfKr) / sum(opts.KfKr); R.eta = R.K / (R.K + h); end
R.u = u; R.f = f; R.bc = bc; R.n = nE;
end

function f = couple(F, set, T)
f = zeros(6 * size(F.X, 1), 1); arm = 0;
for k = 1:numel(set), arm = arm + F.X(F.id.(set{k}), 2) - F.X(F.id.([set{k} '_']), 2); end
Fz = T / arm;                                              % equal force per node, total moment = T
for k = 1:numel(set), f(6*F.id.(set{k}) - 3) = +Fz; f(6*F.id.([set{k} '_']) - 3) = -Fz; end
end

function th = pairRoll(F, u, set)
th = 0;
for k = 1:numel(set)
    a = F.id.(set{k}); b = F.id.([set{k} '_']);
    th = th + (u(6*a - 3) - u(6*b - 3)) / (F.X(a, 2) - F.X(b, 2));
end
th = th / numel(set);
end

function v = getf(s, f, d), if isfield(s, f), v = s.(f); else, v = d; end, end
