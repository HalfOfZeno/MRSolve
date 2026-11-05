% dev_mr005f_nodes (5 Nov 2026, MR005-F): the MR004 pass-2 NODE-WINDOW step (tests/dev/dev_mr004_stage2b_nodes.m) that the
% MR005-F chain had left out. Actuation-only re-solve of the picked FRONT (wishbones / tie rod held, so the kinematics and
% the slid front legs do not move) with
%   (a) frame-tube clearance: pushrod body, damper body, rocker tips clear every tube surface by the team 15 mm (own host
%       5 mm) at droop / ride / bump, tubes taken at 31.75 mm OD (the largest tier-1 size) so it holds for any sizing;
%   (b) node windows: rocker pivot and damper eye within 1 OD (25.4 mm, plan view) of a 3-D joint of the upper FBHS, so the
%       bracket load enters a joint, not a span (rp.actuationNodes, opt/ranked/evaluateActuationR.m).
% Why: on the bandsFirst generic front the damper eye sat 161 mm from a joint (damper lateral stuck, ratio 1.99) and the
% slide left the actuation 5.8 mm into a tube (gMax 5.78). Falls back to (a) only when (b) is infeasible.
% Reads / rewrites reports/MR005F/solve_front_final.mat (the pre-nodes file is kept as solve_front_final_prenodes.mat).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005F');
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
fprintf('MR005-F nodes start %s\n', datestr(now));
% env MR005F_NODES_IN / _OUT (defaults solve_front_final.mat both) and MR005F_NODES_MODES (default 'N,N60,C')
fIn = getenv('MR005F_NODES_IN'); if isempty(fIn), fIn = 'solve_front_final.mat'; end
fOut = getenv('MR005F_NODES_OUT'); if isempty(fOut), fOut = fIn; end
modes = strsplit(getenv('MR005F_NODES_MODES'), ','); if isempty(modes{1}), modes = {'N', 'C'}; end
% N60 is OFF by default (5 Nov 2026): on the rctrail front it was feasible but the sized frame came out with 16 stuck
% members (FBHS upper 13x, rocker lateral 12.7x, mountFlags 58 kN at FBCP / FDCP vs 11-13 kN from frameLoadCasesFE -
% unresolved); clearance-only C gave the usual 7. Re-enable with MR005F_NODES_MODES=N,N60,C once that is understood.
fF = fullfile(out, fIn); L = load(fF); Rr = load(fullfile(out, 'solve_rear_final.mat'));
lay = mr005fLayout(); Ly = load(lay);
car = mr005fSetFront(carMR005(struct('geometry', false, 'frame', false, 'layoutPath', lay)), L.hp, Rr.hp);
vf = fullfile(tempdir, 'mr005f_nodes.txt'); exportFrameVariables(car, Ly.S, Ly.B, vf); FM = frameMacroModel(vf);
[ft, nodes, info] = actuationFrameSets(FM); disp(info);
% 5 Nov 2026: the upper-FBHS joints only (MR004's set) were infeasible on the bandsFirst generic front (window g 175 mm:
% rocker pivot at X -4, damper eye at X 14 / Y 30, nearest FBHS joint 103 mm forward). Every front-bay junction where
% >= 3 tubes meet (bulkhead, FBHS, posts, Front Hoop; actuation laterals and engine runs excluded) is the node set.
nodes = frontBayJoints(FM); fprintf('node set: %d front-bay joints\n', size(nodes, 1));
ak = getfield_or(car.chassis, 'actuationKeepOutFront', struct());
ak.frameTubes = ft; ak.pushrodR = car.structure.compliance.linkTube_mm(1) / 2; ak.damperBodyR = car.setup.damper.envelope.bodyR_mm;
ak.hostClearance = 5; carC = car; carC.chassis.actuationKeepOutFront = ak;
ak.actuationNodes = struct('pivot', nodes, 'damperChassis', nodes, 'window', 25.4); carN = car; carN.chassis.actuationKeepOutFront = ak;
% second try at 60 mm: the suite's own bracket threshold (optimizeFrameMembers mountFlags: > 60 mm from a junction
% needs a bracket), so inside it the CAD closes the joint with a gusset plate rather than a span
ak.actuationNodes.window = 60; carN60 = car; carN60.chassis.actuationKeepOutFront = ak;
rp = rankedParams(carN, 'front'); c0 = hpToCorner(L.hp, rp, 'front'); [da0, ga0] = evaluateActuationR(c0, rp);
fprintf('picked front as solved: tube clearance g %.1f mm, node window g %.1f mm, max g %.3g (%d tubes, %d nodes)\n', da0.tubeClearanceG, da0.nodeWindowG, max(ga0), size(ft, 1), size(nodes, 1));
tries = {carN, 'N'; carN60, 'N60'; carC, 'C'};
tries = tries(ismember(tries(:, 2), modes), :); done = max(ga0) <= 1e-4;
if done, fprintf('already passes - unchanged\n'); end
for t = 1:size(tries, 1) * ~done
    cT = tries{t, 1}; rpT = rankedParams(cT, 'front');
    [hp, RR] = optimizeCornerRanked(cT, 'front', struct('seed', 'car', 'nStarts', 10, 'stages', 'actuation', 'rng', 11, 'progress', prog));
    c1 = hpToCorner(hp, rpT, 'front'); [d1, g1] = evaluateCornerR(c1, rpT); [da1, ga1] = evaluateActuationR(c1, rpT);
    fprintf('[%s] feasible %d gMax %.3g | MR %.3f prog %.3f | tube g %.1f node g %.1f | pivot %s damper eye %s\n', tries{t, 2}, RR.feasible, RR.gMax, ...
        da1.motionRatio, da1.progression, da1.tubeClearanceG, da1.nodeWindowG, mat2str(round((c1.rocker.p1 + c1.rocker.p2) / 2, 1)), mat2str(round(c1.damper.chassis, 1)));
    disp(RR.actuationStages);
    if RR.feasible
        if strcmp(fIn, fOut), copyfile(fF, fullfile(out, strrep(fIn, '.mat', '_prenodes.mat'))); end
        RR.cornerStages = L.RR.cornerStages; nodesMode = tries{t, 2}; S = L; S.hp = hp; S.RR = RR; S.d1 = d1; S.da1 = da1; S.nodesMode = nodesMode; %#ok<STRNU>
        save(fullfile(out, fOut), '-struct', 'S'); fprintf('%s written (mode %s)\n', fOut, nodesMode); done = true; break
    end
    fprintf('  INFEASIBLE [%s]\n', tries{t, 2});
end
if ~done, fprintf('NODES: no feasible actuation - picked front kept as is\n'); end
fprintf('NODES DONE %s\n', datestr(now));

function P = frontBayJoints(FM)
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V;
nm = mem.name(em); skip = strcmp(mem.role(em), 'engine') | contains(nm, {'rocker lateral', 'damper lateral'});
cnt = accumarray(reshape(E(~skip, :), [], 1), 1, [size(X, 1) 1]);
P = X(cnt >= 3 & X(:, 1) < V.FH_X + 150 & X(:, 2) > -30, :);
end
function [ft, nodes, info] = actuationFrameSets(FM)
% = dev_mr004_stage2b_nodes (front): tubes near the front axle (left side + laterals, actuation laterals and engine excluded)
% for the clearance check, and the 3-D joints of the upper FBHS (a member out of the rail / lateral plane by >= 25 deg)
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V;
nm = mem.name(em); role = mem.role(em);
skip = strcmp(role, 'engine') | contains(nm, {'rocker lateral', 'damper lateral', 'rear damper bridge'});
A = X(E(:, 1), :); B = X(E(:, 2), :);
near = min(A(:, 1), B(:, 1)) < V.FH_X + 150; side = max(A(:, 2), B(:, 2)) > -30;
k = ~skip & near & side; rT = 31.75 / 2;
ft = [A(k, :), B(k, :), repmat(rT, nnz(k), 1)];
hm = find(strcmp(mem.name, 'FBHS upper_L')); eh = find(ismember(em, hm));
on = unique(E(eh, :)); pa = X(on, :); [~, i1] = min(pa(:, 1)); [~, i2] = max(pa(:, 1)); u = pa(i2, :) - pa(i1, :); u = u / norm(u);
nrm = cross(u, [0 1 0]); nrm = nrm / norm(nrm);
nodes = zeros(0, 3); rows = cell(0, 3);
for n = on'
    ie = find(any(E == n, 2)); other = ie(~ismember(em(ie), hm) & ~skip(ie));
    if isempty(other), continue, end
    best = 0; who = '';
    for e = other'
        o = E(e, E(e, :) ~= n); d = X(o, :) - X(n, :); d = d / norm(d);
        if abs(d * nrm') > best, best = abs(d * nrm'); who = mem.name{em(e)}; end
    end
    if best >= sind(25), nodes(end + 1, :) = X(n, :); rows(end + 1, :) = {round(X(n, :), 1), who, round(asind(best), 1)}; end %#ok<AGROW>
end
info = cell2table(rows, 'VariableNames', {'node_mm', 'outOfPlaneMember', 'angle_deg'});
end
