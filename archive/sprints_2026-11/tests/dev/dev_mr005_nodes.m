% dev_mr005_nodes (4 Nov 2026): actuation re-solve with the rocker pivot AND the damper chassis eye constrained to frame
% NODES (user, 4 Nov: "constrain the damper and rocker axis to a node") - the frame member optimiser found the actuation
% laterals / rear upper rail overstressed (static 1.5-2.1x) because the brackets load the tubes 40-230 mm from a joint.
% Node window: within 1 OD (25.4 mm, plan view) of a 3-D joint of the host rail (a joint with a member out of the rail's
% plane, >= 25 deg: rp.actuationNodes, opt/ranked/evaluateActuationR), plus the 15 mm frame-tube clearance and the 40 deg
% transmission angle. Wishbones and tie rod held. Fallback: window 2 OD (still at a joint's gusset reach).
% env MR005_NODES_AXLE = front | rear, MR005_NODES_FRONT / MR005_NODES_REAR = the corner solve files to use.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005');
axle = getenv('MR005_NODES_AXLE'); fF = getenv('MR005_NODES_FRONT'); fR = getenv('MR005_NODES_REAR');
fprintf('MR005 %s actuation on nodes (front %s, rear %s) start %s\n', axle, fF, fR, datestr(now));
car = carMR005(struct('geometry', false, 'frame', false)); Ly = load(fullfile(out, 'MR005_layout.mat'));
F = load(fullfile(out, fF)); Rr = load(fullfile(out, fR)); car = mr005SetGeo(car, F.hp, Rr.hp);
vf = fullfile(tempdir, sprintf('mr005_nodes_%s.txt', axle)); exportFrameVariables(car, Ly.S, Ly.B, vf); FM = frameMacroModel(vf);
[ft, nodes, info] = actuationSets(FM, axle); disp(info);
akn = 'actuationKeepOutFront'; if strcmp(axle, 'rear'), akn = 'actuationKeepOutRear'; end
ak = getfield_or(car.chassis, akn, struct()); ak.frameTubes = ft; ak.pushrodR = car.structure.compliance.linkTube_mm(1) / 2;
ak.damperBodyR = car.setup.damper.envelope.bodyR_mm; ak.hostClearance = 5;
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
for w = [25.4 50.8]
    ak.actuationNodes = struct('pivot', nodes, 'damperChassis', nodes, 'window', w); car.chassis.(akn) = ak;
    [hp, RR] = optimizeCornerRanked(car, axle, struct('seed', 'car', 'nStarts', 10, 'stages', 'actuation', 'rng', 11, 'progress', prog));
    rp = rankedParams(car, axle); c1 = hpToCorner(hp, rp, axle); [d1, g1] = evaluateCornerR(c1, rp); [da1, ga1] = evaluateActuationR(c1, rp);
    fprintf('%s window %.1f: feasible %d gMax %.3g | MR %.3f prog %.3f | node g %.1f tube g %.1f | transmission %.1f | pivot %s eye %s\n', axle, w, RR.feasible, ...
        max([g1(:); ga1(:)]), da1.motionRatio, da1.progression, da1.nodeWindowG, da1.tubeClearanceG, getfield_or(da1, 'transmissionAngleMin_deg', NaN), ...
        mat2str(round((c1.rocker.p1 + c1.rocker.p2) / 2, 1)), mat2str(round(c1.damper.chassis, 1)));
    if RR.feasible
        win = w; save(fullfile(out, sprintf('solve_%s_N.mat', axle)), 'hp', 'RR', 'd1', 'g1', 'da1', 'win'); break
    end
end
fprintf('NODES %s DONE %s\n', axle, datestr(now));

function [ft, nodes, info] = actuationSets(FM, axle)
% = dev_mr004_stage2b_nodes' actuationFrameSets: the frame tubes near the axle (clearance) and the 3-D joints of the
% actuation host rail (upper FBHS front, rear upper rail rear) - a joint counts when a member leaves the rail's plane by >= 25 deg
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V; nm = mem.name(em); role = mem.role(em);
skip = strcmp(role, 'engine') | contains(nm, {'rocker lateral', 'damper lateral', 'rear damper bridge'});
A = X(E(:, 1), :); B = X(E(:, 2), :);
if strcmp(axle, 'front'), near = min(A(:, 1), B(:, 1)) < V.FH_X + 150; else, near = max(A(:, 1), B(:, 1)) > V.MH_X - 150; end
k = ~skip & near & max(A(:, 2), B(:, 2)) > -30; ft = [A(k, :), B(k, :), repmat(31.75 / 2, nnz(k), 1)];
if strcmp(axle, 'front'), host = 'FBHS upper_L'; else, host = 'rear upper rail_L'; end
hm = find(strcmp(mem.name, host)); eh = find(ismember(em, hm));
on = unique(E(eh, :)); pa = X(on, :); [~, i1] = min(pa(:, 1)); [~, i2] = max(pa(:, 1)); u = pa(i2, :) - pa(i1, :); u = u / norm(u);
nrm = cross(u, [0 1 0]); nrm = nrm / norm(nrm); nodes = zeros(0, 3); rows = cell(0, 3);
for n = on'
    ie = find(any(E == n, 2)); other = ie(~ismember(em(ie), hm) & ~skip(ie)); if isempty(other), continue, end
    best = 0; who = '';
    for e = other'
        o = E(e, E(e, :) ~= n); d = X(o, :) - X(n, :); d = d / norm(d);
        if abs(d * nrm') > best, best = abs(d * nrm'); who = mem.name{em(e)}; end
    end
    if best >= sind(25), nodes(end + 1, :) = X(n, :); rows(end + 1, :) = {round(X(n, :), 1), who, round(asind(best), 1)}; end %#ok<AGROW>
end
info = cell2table(rows, 'VariableNames', {'node_mm', 'outOfPlaneMember', 'angle_deg'});
end
