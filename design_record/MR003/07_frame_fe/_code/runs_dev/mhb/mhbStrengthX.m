function Q = mhbStrengthX(M, S, car, opts)
%BFESTRENGTH Strength screen of a bfe frame model (17 Nov 2026, MR003 r4; SHADOW runs/_dev/frame2).
% Adapter onto the suite's own load-case chain: structure/frameLoadCasesFE (lap-sim peaks, 3 g bump, 3 g + 2 g curb per
% wheel, chain pull, lumped masses) + structure/frameFE (beam FE with inertia relief). The engine is a stiff massless tie
% between its four bosses and its CG (frameFE role 'engine'), so the mount members see the real engine loads.
%   M must contain the boss nodes EA EB EC ED (opts.extraNodes of bfeModelR3) and the mount members.
% Allowables (opt/optimizeFrameMembers): welded yield 180 MPa (FS T 3.2.4); SF 1.5 on recurring lap-sim cases, 1.15 on
% the rare design cases; Euler buckling SF 2.0 with K 0.8 over the run between brace points (frameFE Lb).
if nargin < 4 || isempty(opts), opts = struct(); end
F = bfeBuild(M); X = F.X; E = F.E; id = F.id; nE0 = size(E, 1);
sec = [F.D(:), F.t(:)]; role = repmat({'tube'}, nE0, 1); lab = F.lab(:);
Cm = car.mass.components; ie = find(contains({Cm.name}, 'Engine'), 1); cg = [Cm(ie).x_mm Cm(ie).y_mm Cm(ie).z_mm];
X(end + 1, :) = cg; ncg = size(X, 1); bn = {'EA', 'EB', 'EC', 'ED'};
for k = 1:4, E(end + 1, :) = [ncg id.(bn{k})]; sec(end + 1, :) = [60 6]; role{end + 1} = 'engine'; lab{end + 1} = ['ENGINE-' bn{k}]; end %#ok<AGROW>
% members = runs of elements through nodes that only split a tube (two elements, collinear within 3 deg)
nE = size(E, 1); nN = size(X, 1); s = []; t = [];
for n = 1:nN
    es = find(any(E == n, 2)); if numel(es) ~= 2, continue, end
    u1 = diff(X(E(es(1), :), :)); u2 = diff(X(E(es(2), :), :)); c = abs(u1 * u2') / norm(u1) / norm(u2);
    if c > cosd(3) && ~any(strcmp(role(es), 'engine')), s(end + 1) = es(1); t(end + 1) = es(2); end %#ok<AGROW>
end
bins = conncomp(graph(s, t, [], nE)); [~, ~, em] = unique(bins(:));
mr = cell(max(em), 1); for k = 1:max(em), mr{k} = role{find(em == k, 1)}; end
sm = zeros(max(em), 2); for k = 1:max(em), sm(k, :) = sec(find(em == k, 1), :); end
FM = struct('X', X, 'E', E, 'elMember', em, 'members', table(mr, 'VariableNames', {'role'}));
FM.stations = struct('BB', M.allNodes.BB, 'PB', M.allNodes.PB);
hpF = car.geometry.hpFront; hpR = car.geometry.hpRear; H = M.hosts; LN = struct(); LP = struct();
map = {'FUFAI', H.FUFAI, hpF.upper.legPoints(1, :); 'FURAI', H.FURAI, hpF.upper.legPoints(2, :); 'FLFAI', H.FLFAI, hpF.lower.legPoints(1, :);
       'FLRAI', H.FLRAI, hpF.lower.legPoints(2, :); 'TRI', getf(opts, 'rackNode', 'PU'), hpF.tie.inner0; 'FBCP', getf(opts, 'frontRockerNode', 'PU'), hpF.bellcrank.pivot;
       'FDCP', getf(opts, 'frontDamperNode', 'BX'), hpF.damper.chassisPoint;
       'RUFAI', H.RUFAI, hpR.upper.legPoints(1, :); 'RURAI', H.RURAI, hpR.upper.legPoints(2, :); 'RLFAI', H.RLFAI, hpR.lower.legPoints(1, :);
       'RLRAI', H.RLRAI, hpR.lower.legPoints(2, :); 'RTLI', getf(opts, 'toeNode', 'PB'), hpR.tie.inner0; 'RBCP', getf(opts, 'rearRockerNode', 'PM'), hpR.bellcrank.pivot;
       'RDCP', getf(opts, 'rearDamperNode', 'PB'), hpR.damper.chassisPoint};
for k = 1:size(map, 1)
    nm = map{k, 2}; p = map{k, 3}(:)';
    if ~getf(opts, 'tabArm', true), p = X(id.(nm), :); end
    LN.([map{k, 1} '_L']) = id.(nm); LP.([map{k, 1} '_L']) = p;
    nr = [nm '_']; if ~isfield(id, nr), nr = nm; end
    pr = p .* [1 -1 1]; if ~getf(opts, 'tabArm', true), pr = X(id.(nr), :); end; LN.([map{k, 1} '_R']) = id.(nr); LP.([map{k, 1} '_R']) = pr;
end
if getf(opts, 'chain', true), LN.DIFF_L = id.DLa; LN.DIFF_R = id.DLb; LN.DIFFU_L = id.DHa; LN.DIFFU_R = id.DHb; end   % opts.chain false: chain loop closed inside engine + carrier plates
LN.ENG_A = id.EA; LN.ENG_B = id.EB; LN.ENG_C = id.EC; LN.ENG_D = id.ED; LN.ENG_CG = ncg;
% 18 Nov 2026: wing mount loads (structure/aeroMountLoads needs the AFW / ARW load nodes; without them the wings load only the tyres).
% opts.aero.FW / .RW = {upper node, upper point (left), lower node, lower point (left)}, opts.aero.c = [AFW_CX AFW_CZ ARW_CX ARW_CZ] (mm),
% opts.aero.CL / .cop / .LD = levels for the MOUNT loads only (the tyre loads stay those of opts.cases).
if isfield(opts, 'aero') && ~isempty(opts.aero)
    aw = {'AFW', opts.aero.FW; 'ARW', opts.aero.RW};
    for w = 1:2, d = aw{w, 2};
        for sg = [1 -1], sd = '_L'; nu = d{1}; nl = d{3};
            if sg < 0, sd = '_R'; if isfield(id, [nu '_']), nu = [nu '_']; end; if isfield(id, [nl '_']), nl = [nl '_']; end, end
            LN.([aw{w, 1} 'U' sd]) = id.(nu); LP.([aw{w, 1} 'U' sd]) = d{2} .* [1 sg 1]; LN.([aw{w, 1} 'L' sd]) = id.(nl); LP.([aw{w, 1} 'L' sd]) = d{4} .* [1 sg 1];
        end
    end
end
FM.loadNode = LN; FM.loadPoint = LP;
FM.V = struct('SPR_X', S.engine.spr(1), 'SPR_Y', S.engine.spr(2), 'SPR_Z', S.engine.spr(3), 'DIFF_X', S.diff.x, 'DIFF_Z', S.diff.z, ...
    'RWC_Z', hpR.wheel.staticRadius, 'MH_ZTAPER', S.mh.zTaper, 'MH_X', S.mh.x, 'MH_BASE_Z', S.mh.baseZ, 'MH_LEAN', 0, 'MH_Y', S.mh.y, ...
    'SIS_LO_Z', S.sisLoZ, 'FLOOR_X1', 800, 'FLOOR_X2', 960);
lo = struct(); if isfield(opts, 'cases'), lo.cases = opts.cases; end
carL = car; if isfield(opts, 'aero') && ~isempty(opts.aero), FM.V.AFW_CX = opts.aero.c(1); FM.V.AFW_CZ = opts.aero.c(2); FM.V.ARW_CX = opts.aero.c(3); FM.V.ARW_CZ = opts.aero.c(4);
    carL.aero.CL = opts.aero.CL / carL.aero.A; carL.aero.CoP_front_frac = opts.aero.cop; carL.aero.wingLD = opts.aero.LD; end
if getf(opts, 'noDriver', false), cmx = carL.mass.components; carL.mass.components = cmx(~contains({cmx.name}, 'river')); end
[LC, mN, info] = frameLoadCasesFE(carL, FM, lo);
if isfield(opts, 'extra') && ~isempty(opts.extra), if getf(opts, 'extraOnly', false), LC = LC([]); end, for kx = 1:numel(opts.extra), Fx = zeros(nN, 6); for jx = 1:size(opts.extra(kx).loads, 1), ix = id.(opts.extra(kx).loads{jx, 1}); Fx(ix, :) = Fx(ix, :) + opts.extra(kx).loads{jx, 2}; end, LC(end + 1) = struct('name', opts.extra(kx).name, 'F', Fx, 'kind', 'design'); end, end   % mhb: extra nodal load cases
rho = 7.85e-6; d = sec(:, 1) - 2 * sec(:, 2); A = pi / 4 * (sec(:, 1).^2 - d.^2); Lel = vecnorm(X(E(:, 2), :) - X(E(:, 1), :), 2, 2);
elM = rho * A .* Lel; elM(strcmp(role, 'engine')) = 0; mT = accumarray([E(:, 1); E(:, 2)], [elM; elM] / 2, [nN 1]);
R = mhbFrameFE(FM, sm, LC, struct('nodeMass', mN + mT, 'torsion', false, 'Iscale', getf(opts, 'Iscale', 1), 'release', {mhbRelease(X, E, lab, getf(opts, 'rel', []))}));   % mhb: end releases
Q.LC = LC; Q.X = X; Q.E = E; Q.nodeMass = mN + mT;   % 18 Nov 2026: load vectors out, for the load-path audit
Q.ok = R.ok; Q.cases = {LC.name}; Q.kind = {LC.kind}; Q.info = info; Q.residualRel = R.residualRel; Q.lab = lab; Q.role = role;
if ~R.ok, return, end
Sy = getf(opts, 'Sy', 180); SFr = getf(opts, 'SFr', 1.5); SFd = getf(opts, 'SFd', 1.15); SFb = 2.0; Kb = 0.8; Em = 200e3; Q.allow = struct('Sy', Sy, 'SFr', SFr, 'SFd', SFd);
D = R.D; Ar = R.A; I = pi / 64 * (D.^4 - (D - 2 * R.t).^4); isD = strcmp(Q.kind, 'design'); allow = Sy ./ (SFr + (SFd - SFr) * isD);   % 1 x cases
sa = R.tension ./ Ar; sb = R.bending .* (D / 2) ./ I; tq = R.torque .* (D / 2) ./ (2 * I);
vm = sqrt((abs(sa) + sb).^2 + 3 * tq.^2); Q.util = vm ./ allow;
Pcr = pi^2 * Em * I ./ (Kb * R.Lb).^2; Q.butil = max(-R.tension, 0) * SFb ./ Pcr;
Q.util(R.isEngine, :) = 0; Q.butil(R.isEngine, :) = 0;
[u, ic] = max(Q.util, [], 2); [b, ib] = max(Q.butil, [], 2);
Q.table = table(lab, F_tube(F, role), round(R.L), round(R.Lb), u, Q.cases(ic)', b, Q.cases(ib)', max(abs(R.tension), [], 2), max(R.bending, [], 2) / 1000, ...
    'VariableNames', {'member', 'tube', 'L', 'Lb', 'util', 'utilCase', 'buckling', 'bucklingCase', 'Nmax_N', 'Mmax_Nm'});
Q.table = sortrows(Q.table, 'util', 'descend'); Q.R = R; Q.massTube = sum(elM); Q.chain_N = info.chain_N;
end
function c = F_tube(F, role), c = [F.tube(:); repmat({'ENG'}, nnz(strcmp(role, 'engine')), 1)]; end
function v = getf(s, f, d), if isfield(s, f), v = s.(f); else, v = d; end, end
