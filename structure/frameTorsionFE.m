function T = frameTorsionFE(S, opts)
%FRAMETORSIONFE Torsional stiffness of the tube frame from a 3-D beam finite-
% element model built from the MR003 stations (2 Nov 2026), so every station
% candidate gets its own K before any SolidWorks study exists.
%
%   T = frameTorsionFE(S)          S = chassis/frameStations output
%   opts.nodes      struct of extra Z heights: usisF, usisR, lowPickF, lowPickR
%                   (default: the USIS band middle, base + 25)
%   opts.engine     true: engine as a stressed member between its four mounts
%                   (default false - MR002E is not designed that way)
%   T.K_NmPerDeg    wheel-to-wheel style stiffness: rear suspension nodes held
%                   vertically, a vertical couple on the front suspension nodes
%   T.mass_kg       tube mass of the model;  T.members (table), T.sens (per-
%                   member strain-energy share: where stiffness comes from)
%
% MODEL. 3-D Euler-Bernoulli frame elements (12 DOF), rigid welded joints,
% E 200 GPa (F.3.4.2), G 77 GPa. Topology = MR002_build_car_D.bas (the
% bulkhead, FBHS with the two posts, Front Hoop, SIS bay, Main Hoop with the
% harness bar, braces, rear post, laterals and floor X-brace). The load goes
% in WHERE THE SUSPENSION PUTS IT - split over the four front pickup nodes
% per side - and the rear is held at the four rear pickup nodes, which is how
% a wheel-to-wheel test loads the frame (the point MR002E's two idealisations
% disagreed on by 56 %). Teaching note: a space frame is stiff in torsion only
% where every bay is triangulated in the plane that carries the shear; the
% sensitivity table shows which tubes carry the strain energy - the cockpit
% bay, open on top for the driver, is normally the weak link (Milliken ch. 20).
% Use the ABSOLUTE number with care (joints are not rigid, tabs flex); use
% RATIOS between candidates - optimizeFrameLayout scales the MR002E 2302.
if nargin < 2 || isempty(opts), opts = struct(); end
r = S.tubeR; base = S.fh.baseZ;
usisF = getfield_or(opts, 'usisF', 375); usisR = getfield_or(opts, 'usisR', 375); lowF = base + 25; lowR = base + 25;
mhx = @(z) S.mh.x + (z - S.mh.baseZ) * tand(S.mh.lean);
fx = S.fh.x; fy = S.fh.y; bx = S.bh.x; by = S.bh.y; my = S.mh.y; px = S.post.x; py = S.post.y;
ftop = S.fh.topZ; fR = S.fh.r;
% --- nodes (+Y side; mirrored with Y -> -Y) ---------------------------------
N = struct();
N.BB = [bx by S.bh.z0]; N.BT = [bx by S.bh.z1];
N.F1 = [fx fy base]; N.F7 = [fx fy lowF]; N.F8 = [fx fy usisF]; N.FUp = [fx fy 412];
N.FB = [fx fy 670]; N.FT = [fx fy - fR ftop];                         % brace node on the hoop, top corner
t = (-50 - bx) / (fx - bx);                                           % FBHS posts under the front-leg pickups
N.PL = N.BB + t * (N.F1 - N.BB); N.PU = N.BT + t * (N.FUp - N.BT);
N.M1 = [mhx(base) my base]; N.M7 = [mhx(lowR) my lowR]; N.M8 = [mhx(usisR) my usisR];
hzM3 = 660; if isfield(S, 'harness') && numel(S.harness) == 2, hzM3 = S.harness(2); end   % 16 Nov 2026: the stations' harness bar
N.M3 = [mhx(hzM3) my hzM3]; N.MB = [S.mh.braceAt(1) 180 S.mh.braceAt(2)]; N.MT = [S.mh.topSurf(1) 150 S.mh.topSurf(2) - r];
N.PB = [px py base]; N.PM = [px py 513]; N.PT = [px py S.post.zTop];
fl = [800 960];
N.FL1 = [fl(1), fy + (my - fy) * (fl(1) - fx) / (N.M1(1) - fx), base];
N.FL2 = [fl(2), fy + (my - fy) * (fl(2) - fx) / (N.M1(1) - fx), base];
nm = fieldnames(N); n1 = numel(nm);
X = zeros(2 * n1, 3); id = struct();
for k = 1:n1
    X(k, :) = N.(nm{k}); X(n1 + k, :) = N.(nm{k}) .* [1 -1 1];
    id.(nm{k}) = k; id.([nm{k} '_']) = n1 + k;
end
% --- members: {a, b, size, mirror?} -----------------------------------------
side = {'BB','BT','B'; 'BB','PL','C'; 'PL','F1','C'; 'BT','PU','C'; 'PU','FUp','C'; 'PL','PU','C'; 'BT','F1','C'; ...
        'BT','FB','B'; 'F1','F7','A'; 'F7','F8','A'; 'F8','FUp','A'; 'FUp','FB','A'; 'FB','FT','A'; ...
        'F1','M1','B'; 'F8','M8','B'; 'F1','M8','B'; 'F1','FL1','C'; 'FL1','FL2','C'; 'FL2','M1','C'; ...
        'M1','M7','A'; 'M7','M8','A'; 'M8','M3','A'; 'M3','MB','A'; 'MB','MT','A'; ...
        'MB','PT','B'; 'PB','PM','C'; 'PM','PT','C'; 'M1','PB','C'; 'PT','M8','C'; 'M8','PB','C'; 'M3','PT','C'; 'M7','PB','C'};
cross_ = {'BB','B'; 'BT','B'; 'F1','C'; 'F7','C'; 'FT','A'; 'M1','C'; 'M3','A'; 'MT','A'; 'PB','C'; 'PM','C'; 'PT','C'};
E = zeros(0, 2); sz = {};
for k = 1:size(side, 1)
    E(end+1, :) = [id.(side{k,1}), id.(side{k,2})]; sz{end+1} = side{k,3}; %#ok<AGROW>
    E(end+1, :) = [id.([side{k,1} '_']), id.([side{k,2} '_'])]; sz{end+1} = side{k,3}; %#ok<AGROW>
end
for k = 1:size(cross_, 1)
    E(end+1, :) = [id.(cross_{k,1}), id.([cross_{k,1} '_'])]; sz{end+1} = cross_{k,2}; %#ok<AGROW>
end
E(end+1, :) = [id.F7, id.F1_]; sz{end+1} = 'C'; E(end+1, :) = [id.F7_, id.F1]; sz{end+1} = 'C';          % FH base A-frame
E(end+1, :) = [id.F1, id.FL2_]; sz{end+1} = 'C'; E(end+1, :) = [id.F1_, id.FL2]; sz{end+1} = 'C';        % floor X-brace
E(end+1, :) = [id.BB, id.BT_]; sz{end+1} = 'C';                                                        % bulkhead diagonal
if getfield_or(opts, 'engine', false)
    E(end+1, :) = [id.M3, id.PM_]; sz{end+1} = 'E'; E(end+1, :) = [id.M3_, id.PM]; sz{end+1} = 'E';
end
prof = struct('A', [25 2.5], 'B', [25.4 1.6], 'C', [25.4 1.24], 'E', [60 5]);
Em = 200e3; Gm = 77e3; rho = 7.85e-6;                                       % N/mm^2, kg/mm^3
nN = size(X, 1); nE = size(E, 1); K = sparse(6 * nN, 6 * nN); mass = 0; Lm = zeros(nE, 1); ke = cell(nE, 1); Tr = ke;
for e = 1:nE
    p = prof.(sz{e}); D = p(1); d = D - 2 * p(2);
    A = pi / 4 * (D^2 - d^2); I = pi / 64 * (D^4 - d^4); J = 2 * I;
    a = X(E(e, 1), :); b = X(E(e, 2), :); L = norm(b - a); Lm(e) = L; mass = mass + rho * A * L;
    [k, R] = beamK(a, b, A, I, J, Em, Gm);
    dofs = [6 * E(e, 1) - 5 : 6 * E(e, 1), 6 * E(e, 2) - 5 : 6 * E(e, 2)];
    K(dofs, dofs) = K(dofs, dofs) + R' * k * R; ke{e} = k; Tr{e} = R; %#ok<SPRIX>
end
% --- loads and supports -------------------------------------------------------
Fn = 1000;                                                                  % N per front pickup node
front = {'F1', 'F8', 'PL', 'PU'}; rear = {'M1', 'M8', 'PB', 'PT'};
f = zeros(6 * nN, 1); yArm = 0;
for k = 1:numel(front)
    f(6 * id.(front{k}) - 3) = +Fn; f(6 * id.([front{k} '_']) - 3) = -Fn; yArm = yArm + 2 * X(id.(front{k}), 2);
end
Tq = Fn * yArm / 1000;                                                      % N m
fix = [];
for k = 1:numel(rear), fix = [fix, 6 * id.(rear{k}) - 3, 6 * id.([rear{k} '_']) - 3]; end %#ok<AGROW>
fix = [fix, 6 * id.PB - [5 4], 6 * id.PB_ - 5, 6 * id.M1 - 5];              % X, Y rigid-body restraints (statically determinate)
free = setdiff(1:6 * nN, fix);
u = zeros(6 * nN, 1); u(free) = K(free, free) \ f(free);
w = @(nmk) u(6 * id.(nmk) - 3) - u(6 * id.([nmk '_']) - 3);
th = 0; for k = 1:numel(front), th = th + w(front{k}) / (2 * X(id.(front{k}), 2)); end
th = th / numel(front);                                                     % rad, mean over the pickup pairs
T.K_NmPerDeg = Tq / rad2deg(th); T.mass_kg = mass; T.nMembers = nE; T.torque_Nm = Tq;
% per-member strain-energy share (where the stiffness comes from)
U = zeros(nE, 1);
for e = 1:nE
    dofs = [6 * E(e, 1) - 5 : 6 * E(e, 1), 6 * E(e, 2) - 5 : 6 * E(e, 2)]; ul = Tr{e} * u(dofs); U(e) = 0.5 * ul' * ke{e} * ul;
end
lab = arrayfun(@(e) sprintf('%s-%s', nmOf(E(e, 1), nm, n1), nmOf(E(e, 2), nm, n1)), (1:nE)', 'UniformOutput', false);
T.members = table(lab, sz(:), Lm, U / sum(U), 'VariableNames', {'member', 'size', 'length_mm', 'energyShare'});
T.members = sortrows(T.members, 'energyShare', 'descend');
T.X = X; T.E = E; T.lab = lab; T.D = cellfun(@(z) prof.(z)(1), sz(:));
end

function s = nmOf(i, nm, n1)
if i <= n1, s = nm{i}; else, s = [nm{i - n1} '_R']; end
end

function [k, R] = beamK(a, b, A, I, J, E, G)
L = norm(b - a); ex = (b - a) / L;
ref = [0 0 1]; if abs(ex * ref') > 0.9, ref = [0 1 0]; end
ey = cross(ref, ex); ey = ey / norm(ey); ez = cross(ex, ey);
lam = [ex; ey; ez]; R = blkdiag(lam, lam, lam, lam);
k = zeros(12);
EA = E * A / L; GJ = G * J / L; a1 = 12 * E * I / L^3; a2 = 6 * E * I / L^2; a3 = 4 * E * I / L; a4 = 2 * E * I / L;
k([1 7], [1 7]) = EA * [1 -1; -1 1]; k([4 10], [4 10]) = GJ * [1 -1; -1 1];
% bending about z (v, thz) and about y (w, thy)
idx = [2 6 8 12]; k(idx, idx) = [a1 a2 -a1 a2; a2 a3 -a2 a4; -a1 -a2 a1 -a2; a2 a4 -a2 a3];
idx = [3 5 9 11]; k(idx, idx) = [a1 -a2 -a1 -a2; -a2 a3 a2 a4; -a1 a2 a1 a2; -a2 a4 a2 a3];
end
