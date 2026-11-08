% dev_mr004_stage2b_nodes (4 Nov 2026): MR004 pass 2 - actuation-only re-solve with
%  (a) FRAME-TUBE CLEARANCE: pushrod body, damper body and rocker arm tips clear every frame tube surface by the team
%      15 mm at droop / ride / bump (their own host tubes by 5 mm) - nothing stopped a pushrod passing through a pickup
%      post before (opt/ranked/evaluateActuationR.m, rp.frameTubes);
%  (b) NODE WINDOWS (fronts): rocker pivot and damper eye within 1 OD (25.4 mm, plan view) of a 3-D joint of the upper
%      FBHS - a post top, the bulkhead top, the Front Hoop node - so the bracket load enters a joint, not a span
%      (rp.actuationNodes). The rear upper rail's joints (M8, PT) are outside the rear pivot / damper-eye bands (PT needs
%      r + 15 mm for the rocker body, M8 sits 150 mm ahead of the lever / engine band), so the rears get (a) only and
%      their node is the mount synthesis' brace.
% Wishbones and tie rods are HELD (the frame pickups do not move). Writes solve_<axle>_<tag>N.mat (window + clearance) or
% solve_<axle>_<tag>C.mat (clearance only) next to the free solves; a free solve that already passes is copied.
% env MR004_NODES_AXLE = front | rear (default both); MR004_NODES_LIST = 'front:car,rear:car' overrides the list;
% MR004_NODES_DRYRUN = 1 only reports the free solves.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004'); o3 = fullfile(root, 'reports', 'MR003');
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
Ly = load(fullfile(o3, 'MR004tray_layout.mat'));
list = {'front', 'car_tray'; 'front', 'generic_tray'; 'rear', 'car'; 'rear', 'generic'};
ax0 = getenv('MR004_NODES_AXLE'); if ~isempty(ax0), list = list(strcmp(list(:, 1), ax0), :); end
lst = getenv('MR004_NODES_LIST'); if ~isempty(lst), list = cellfun(@(c) strsplit(c, ':'), strsplit(lst, ','), 'UniformOutput', false); list = vertcat(list{:}); end
dry = ~isempty(getenv('MR004_NODES_DRYRUN'));   % report the free solves only
w = 25.4;
fprintf('MR004 stage 2b nodes start %s\n', datestr(now));
for q = 1:size(list, 1)
    axle = list{q, 1}; tag = list{q, 2}; f = fullfile(out, sprintf('solve_%s_%s.mat', axle, tag));
    if ~isfile(f), fprintf('%s %s: no solve file, skipped\n', axle, tag); continue, end
    L = load(f);
    % the partner corner only completes the export (the front bay does not depend on the rear corner, nor the reverse)
    if strcmp(axle, 'front'), P = loadFirst(out, {'solve_rear_car.mat', 'solve_rear_generic.mat'}); hpF = L.hp; hpR = P.hp;
    else, P = loadFirst(out, {'solve_front_car_tray.mat', 'solve_front_generic_tray.mat', 'solve_front_car.mat'}); hpF = P.hp; hpR = L.hp; end
    car = carMR004(struct('variant', 'tray', 'geometry', false, 'frame', false));
    car.geometry.hpFront = hpF; car.geometry.hpRear = hpR;
    car.geometry.wheelbaseBallJoint_mm = hpR.lower.ballJoint0(1) - hpF.lower.ballJoint0(1);
    vf = fullfile(tempdir, sprintf('mr004_nodes_%s_%s.txt', axle, tag));
    exportFrameVariables(car, Ly.S, Ly.B, vf); FM = frameMacroModel(vf);
    [ft, nodes, info] = actuationFrameSets(FM, axle);
    if strcmp(axle, 'rear')
        % the rear upper rail starts at the Main Hoop node at the HELD RUFAI height (the CAD macro's M8), not the SIS-band
        % middle carMR004 assumes before the corner is solved: the tab windows are then measured from the tube the CAD draws
        S = Ly.S; rpH = rankedParams(car, 'rear'); cH = hpToCorner(L.hp, rpH, 'rear'); ur = cH.upper.mf(3);
        x0 = S.mh.x + (ur - S.mh.baseZ) * tand(S.mh.lean); az = car.chassis.actuationPointZRear_mm;
        az.pivotLine = [x0, ur, S.post.x, S.post.zTop]; az.pivotYLine = [x0, S.mh.y, S.post.x, S.post.y];
        az.pivotX(1) = max(x0 + 150, S.engine.box(1, 2) - 150);
        if isfield(az, 'damperYLine'), az.damperLine = az.pivotLine; az.damperYLine = az.pivotYLine; az.damperChassisX(1) = x0 + 60; end
        car.chassis.actuationPointZRear_mm = az;
    end
    akn = 'actuationKeepOutFront'; if strcmp(axle, 'rear'), akn = 'actuationKeepOutRear'; end
    ak = getfield_or(car.chassis, akn, struct());
    ak.frameTubes = ft; ak.pushrodR = car.structure.compliance.linkTube_mm(1) / 2; ak.damperBodyR = car.setup.damper.envelope.bodyR_mm;
    ak.hostClearance = 5; car.chassis.(akn) = ak;
    carC = car;                                                        % clearance only
    if strcmp(axle, 'front'), ak.actuationNodes = struct('pivot', nodes, 'damperChassis', nodes, 'window', w); car.chassis.(akn) = ak; end
    rp = rankedParams(car, axle); c0 = hpToCorner(L.hp, rp, axle); [da0, ga0] = evaluateActuationR(c0, rp);
    fprintf('\n%s %s FREE solve: tube clearance g %.1f mm, node window g %.1f mm, max g %.3g (%d tubes, %d nodes)\n', axle, tag, da0.tubeClearanceG, da0.nodeWindowG, max(ga0), size(ft, 1), size(nodes, 1));
    disp(info);
    sfx = 'C'; if strcmp(axle, 'front'), sfx = 'N'; end
    if dry, continue, end
    if max(ga0) <= 1e-4
        fprintf('  the free solve already passes: copied as %s\n', sfx); copyfile(f, fullfile(out, sprintf('solve_%s_%s%s.mat', axle, tag, sfx))); continue
    end
    tries = {car, sfx}; if strcmp(axle, 'front'), tries(2, :) = {carC, 'C'}; end
    % MR004_NODES_SKIPN = 1: straight to clearance-only (the car_tray front's node window was infeasible: no 3-D joint of the
    % upper FBHS is reachable with the tube clearance and the 40 deg transmission angle)
    if ~isempty(getenv('MR004_NODES_SKIPN')) && strcmp(axle, 'front'), tries = {carC, 'C'}; end
    for t = 1:size(tries, 1)
        cT = tries{t, 1}; rpT = rankedParams(cT, axle);
        [hp, RR] = optimizeCornerRanked(cT, axle, struct('seed', 'car', 'nStarts', 16, 'stages', 'actuation', 'rng', 11, 'progress', prog));
        c1 = hpToCorner(hp, rpT, axle); [d1, g1] = evaluateCornerR(c1, rpT); [da1, ga1] = evaluateActuationR(c1, rpT);
        fprintf('%s %s [%s]: feasible %d gMax %.3g | MR %.3f prog %.3f | tube clearance g %.1f node g %.1f | pivot %s damper eye %s\n', axle, tag, tries{t, 2}, ...
            RR.feasible, RR.gMax, da1.motionRatio, da1.progression, da1.tubeClearanceG, da1.nodeWindowG, mat2str(round((c1.rocker.p1 + c1.rocker.p2) / 2, 1)), mat2str(round(c1.damper.chassis, 1)));
        disp(RR.actuationStages);
        RR.cornerStages = L.RR.cornerStages; if isfield(L.RR, 'polish'), RR.polish = L.RR.polish; end
        if RR.feasible
            d0 = L.d0; seed = L.seed; ns = L.ns; vr = 'tray'; if isfield(L, 'vr'), vr = L.vr; end %#ok<NASGU>
            save(fullfile(out, sprintf('solve_%s_%s%s.mat', axle, tag, tries{t, 2})), 'hp', 'RR', 'd0', 'd1', 'g1', 'axle', 'seed', 'ns', 'vr', 'da1');
            break
        end
        fprintf('  INFEASIBLE [%s]\n', tries{t, 2});
    end
end
fprintf('S2B NODES DONE %s\n', datestr(now));

function S = loadFirst(d, names)
S = [];
for k = 1:numel(names), f = fullfile(d, names{k}); if isfile(f), S = load(f); return, end, end
error('none of %s found', strjoin(names, ', '));
end

function [ft, nodes, info] = actuationFrameSets(FM, axle)
% frame tubes near this axle (left side + laterals) for the clearance check, and the 3-D joints of the actuation host rail
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V;
nm = mem.name(em); role = mem.role(em);
skip = strcmp(role, 'engine') | contains(nm, {'rocker lateral', 'damper lateral', 'rear damper bridge'});   % they follow the solve
A = X(E(:, 1), :); B = X(E(:, 2), :);
if strcmp(axle, 'front'), near = min(A(:, 1), B(:, 1)) < V.FH_X + 150; else, near = max(A(:, 1), B(:, 1)) > V.MH_X - 150; end
side = max(A(:, 2), B(:, 2)) > -30;
k = ~skip & near & side;
rT = 31.75 / 2;   % the largest tier-1 OD the member optimiser may pick (1.25 in): the clearance holds for any size
ft = [A(k, :), B(k, :), repmat(rT, nnz(k), 1)];
if strcmp(axle, 'front'), host = 'FBHS upper_L'; else, host = 'rear upper rail_L'; end
hm = find(strcmp(mem.name, host)); eh = find(ismember(em, hm));
on = unique(E(eh, :)); pa = X(on, :); [~, i1] = min(pa(:, 1)); [~, i2] = max(pa(:, 1)); u = pa(i2, :) - pa(i1, :); u = u / norm(u);
nrm = cross(u, [0 1 0]); nrm = nrm / norm(nrm);   % normal of the plane of the rail and an actuation lateral at the node
nodes = zeros(0, 3); rows = cell(0, 3);
for n = on'
    ie = find(any(E == n, 2)); other = ie(~ismember(em(ie), hm) & ~skip(ie));
    if isempty(other), continue, end
    best = 0; who = '';
    for e = other'
        o = E(e, E(e, :) ~= n); d = X(o, :) - X(n, :); d = d / norm(d);
        if abs(d * nrm') > best, best = abs(d * nrm'); who = mem.name{em(e)}; end
    end
    if best >= sind(25)                   % a member out of that plane: the joint is supported in 3-D
        nodes(end + 1, :) = X(n, :); rows(end + 1, :) = {round(X(n, :), 1), who, round(asind(best), 1)}; %#ok<AGROW>
    end
end
info = cell2table(rows, 'VariableNames', {'node_mm', 'outOfPlaneMember', 'angle_deg'});
end
