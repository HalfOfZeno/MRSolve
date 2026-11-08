% dev_mr002_design (26 Oct 2026): MR002 = MR001 re-solved with the frame-driven pickup
% constraints (car/carMR002.m): front legs on the hoops, rear legs on the brace post,
% narrower half-widths, rack at X -290..-150 / |Y| <= 135 / Z ~215; then the packaging
% checks the CAD iteration asked for (half-shaft angles / plunge / clearance, arm-to-tube
% 15 mm, arm-to-pedal-box 25 mm, tyre vs side panel at full lock + bump, lowest pickup Z),
% exports to reports/MR002 and a seed-vs-MR001-vs-MR002 event comparison.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR002'); if ~isfolder(out), mkdir(out); end
gfile = fullfile(out, 'MR002_geometry.mat');
if isfile(gfile)
    if ~isfile(fullfile(out, 'MR002_front.mat')), G = load(gfile); hpF = G.hpFront; RF = struct('kept', true); save(fullfile(out, 'MR002_front.mat'), 'hpF', 'RF'); end
    delete(gfile);                                        % always re-solve (the front may be kept via MR002_FRONT=keep)
end
tAll = tic;
car = carMR002();
fprintf('MR002 design %s: hoops %d / %d, rails %d / %d, post %d\n', datestr(now, 'yyyy-mm-dd HH:MM'), car.chassis.frontHoopX_mm, car.chassis.mainHoopX_mm, car.chassis.sideHalfWidth_mm, car.chassis.sideHalfWidthRear_mm, car.chassis.rearPostX_mm);
prog = @(m) fprintf('  %s\n', m);
%% front (MR002_FRONT=keep reuses the previous run's front from reports/MR002/MR002_front.mat)
t0 = tic;
ff = fullfile(out, 'MR002_front.mat');
if strcmpi(getenv('MR002_FRONT'), 'keep') && isfile(ff)
    S = load(ff); hpF = S.hpF; RF = S.RF; fprintf('FRONT kept from %s\n', ff);
else
    [hpF, RF] = optimizeCornerRanked(car, 'front', struct('seed', 'car', 'nStarts', 12, 'stages', 'both', 'progress', prog));
    fprintf('FRONT done in %.0f s: feasible %d gMax %.3f\n', toc(t0), RF.feasible, RF.gMax); disp(RF.cornerStages); if isfield(RF, 'actuationStages'), disp(RF.actuationStages); end
    save(ff, 'hpF', 'RF');
end
%% rear
t0 = tic;
[hpR, RR] = optimizeCornerRanked(car, 'rear', struct('seed', 'car', 'nStarts', 12, 'stages', 'both', 'progress', prog));
fprintf('REAR done in %.0f s: feasible %d gMax %.3f\n', toc(t0), RR.feasible, RR.gMax); disp(RR.cornerStages); if isfield(RR, 'actuationStages'), disp(RR.actuationStages); end
label = sprintf('MR002 ranked design %s (hoops 416 / 1223, post 1660, rack X -290..-150)', datestr(now, 'yyyy-mm-dd HH:MM'));
hpFront = hpF; hpRear = hpR; save(gfile, 'hpFront', 'hpRear', 'label');
save(fullfile(out, 'MR002_design.mat'), 'RF', 'RR', 'label');
%% checks
car = carMR002(); car = carDerive(car, 'standard', true);
rpF = rankedParams(car, 'front'); rpR = rankedParams(car, 'rear');
cF = hpToCorner(car.geometry.hpFront, rpF, 'front'); cR = hpToCorner(car.geometry.hpRear, rpR, 'rear');
zF = (rpF.travelDesign(1):5:rpF.travelDesign(2)).'; zR = (rpR.travelDesign(1):5:rpR.travelDesign(2)).';
rack = linspace(-rpF.rackTravel/2, rpF.rackTravel/2, 7);
pF = solveTravelR(cF, zF, rack); pR = solveTravelR(cR, zR, 0);
chk = struct();
% tubes as segments (centreline), radius 12.7
yF = car.chassis.frontHoopHalfWidth_mm; yR = car.chassis.mainHoopHalfWidth_mm; xp = car.chassis.rearPostX_mm;
zUf = car.geometry.hpFront.upper.legPoints(2, 3); zUr = car.geometry.hpRear.upper.legPoints(1, 3);
tubes = {'front hoop L', [416 yF 75], [416 yF 800]; 'front hoop R', [416 -yF 75], [416 -yF 800]; ...
         'lower rail L', [416 200 75], [1223 200 75]; 'lower rail R', [416 -200 75], [1223 -200 75]; ...
         'upper SIS L', [416 yF zUf], [1223 yR zUr]; 'upper SIS R', [416 -yF zUf], [1223 -yR zUr]; ...
         'main hoop L', [1223 yR 75], [1223 yR 1100]; 'main hoop R', [1223 -yR 75], [1223 -yR 1100]; ...
         'rear post L', [xp 270 75], [xp 270 420]; 'rear post R', [xp -270 75], [xp -270 420]; ...
         'bulkhead lower rail L', [-330 170 75], [416 yF 75]; 'bulkhead upper rail L', [-330 170 350], [416 yF zUf]; ...
         'engine rail L', [1223 yR 75], [xp 270 75]; 'rear upper rail L', [1223 yR zUr], [xp 270 zUr]};
linksF = cornerLinks(cF, pF); linksR = cornerLinks(cR, pR);
[chk.armTubeMin_mm, chk.armTubeWorst] = linkTubeClearance([linksF; linksR], tubes);
pedalBox = [-150 250; -130 130; 70 330];
chk.pedalBoxMin_mm = linkBoxClearance(linksF, pedalBox);
chk.lowestPickupZ_mm = min([car.geometry.hpFront.upper.legPoints(:, 3); car.geometry.hpFront.lower.legPoints(:, 3); car.geometry.hpRear.upper.legPoints(:, 3); car.geometry.hpRear.lower.legPoints(:, 3); car.geometry.hpFront.tie.inner0(3); car.geometry.hpRear.tie.inner0(3)]);
chk.tyreSidePanelMin_mm = tyrePanelClearance(cF, pF, [-330 170; 416 yF], [75 420]);
chk.halfShaft = halfShaftCheck(cR, pR, [1712 150 car.geometry.hpRear.wheel.center0(3)], 60);
disp(chk); disp(chk.halfShaft);
%% steering / column / events / exports
try, St = steeringSystem(car); fprintf('%s\n', strjoin(St.lines, newline)); catch ME, fprintf('steering: %s\n', ME.message); end
a = runAllEvents(car); disp(a.summary(:, 1:4));
try, m1 = carMR001(); m1 = carDerive(m1, 'standard', true); a1 = runAllEvents(m1); fprintf('MR001 (same setup): '); disp(a1.summary(:, 1:4)); catch, end
hardpointsToXlsx(car, fullfile(out, 'MR002_Suspension_Hardpoints.xlsx'));
chassisNodes(car, fullfile(out, 'MR002_chassis_nodes.xlsx')); chassisNodes(car, fullfile(out, 'MR002_chassis_nodes.csv'));
try, exportDrawings(car, out); catch ME, fprintf('drawings: %s\n', ME.message); end
save(fullfile(out, 'MR002_checks.mat'), 'chk', 'a');
fprintf('ALL DONE in %.0f s\n', toc(tAll));

%% ---- local functions ----
function L = cornerLinks(c, pose)
% n x 2 cell of segment end points over poses: upper/lower arm legs, tie rod
L = {pose.UBJ, repmat(c.upper.mf, size(pose.UBJ, 1), 1), 'upper front leg'; pose.UBJ, repmat(c.upper.mr, size(pose.UBJ, 1), 1), 'upper rear leg'; ...
     pose.LBJ, repmat(c.lower.mf, size(pose.LBJ, 1), 1), 'lower front leg'; pose.LBJ, repmat(c.lower.mr, size(pose.LBJ, 1), 1), 'lower rear leg'; ...
     pose.TRO, pose.TRI, 'tie / toe rod'};
ok = pose.valid;
for k = 1:size(L, 1), L{k, 1} = L{k, 1}(ok, :); L{k, 2} = L{k, 2}(ok, :); end
end

function [dmin, worst] = linkTubeClearance(L, tubes)
dmin = inf; worst = '';
for k = 1:size(L, 1)
    for t = 1:size(tubes, 1)
        d = segSegDist(L{k, 1}, L{k, 2}, tubes{t, 2}, tubes{t, 3}) - 12.7 - 8;   % tube radius + arm tube radius (16 mm OD)
        [m, i] = min(d);
        if m < dmin, dmin = m; worst = sprintf('%s vs %s (pose %d)', L{k, 3}, tubes{t, 1}, i); end
    end
end
end

function dmin = linkBoxClearance(L, box)
dmin = inf; t = reshape(linspace(0, 1, 21), 1, 1, []);
for k = 1:size(L, 1)
    P = L{k, 1} + (L{k, 2} - L{k, 1}) .* t; P = reshape(permute(P, [1 3 2]), [], 3);
    d = max(max(box(:, 1).' - P, P - box(:, 2).'), 0); d = vecnorm(d, 2, 2);
    inside = all(P > box(:, 1).' & P < box(:, 2).', 2); d(inside) = -1;
    dmin = min(dmin, min(d) - 8);
end
end

function d = segSegDist(A0, A1, B0, B1)
% min distance between segments A0->A1 (N x 3 each) and the fixed segment B0->B1
t = linspace(0, 0.85, 22); d = inf(size(A0, 1), 1);   % the inboard 15 % of a link ENDS on its tube node - excluded
for i = 1:numel(t)
    P = A0 + (A1 - A0) * t(i);                  % N x 3 on the link
    % point-to-segment distance for every P against B0-B1
    v = B1 - B0; w = P - B0; s = max(0, min(1, (w * v.') / (v * v.')));
    Q = B0 + s .* v; d = min(d, vecnorm(P - Q, 2, 2));
end
end

function dmin = tyrePanelClearance(c, pose, panelXY, zRange)
% tyre torus surface points (outer radius, 5 axial stations) vs a vertical side panel
% from panelXY(1,:) to panelXY(2,:) between zRange; left side only (Y > 0)
dmin = inf; th = linspace(0, 2*pi, 36); ax = linspace(-c.wheel.width/2, c.wheel.width/2, 5);
ok = find(pose.valid).';
for i = ok
    s = pose.spin(i, :); wc = pose.WC(i, :);
    e1 = cross(s, [1 0 0]); e1 = e1 / norm(e1); e2 = cross(s, e1);
    for a = ax
        P = wc + a * s + c.wheel.radius * (cos(th).' * e1 + sin(th).' * e2);
        P = P(P(:, 3) > zRange(1) & P(:, 3) < zRange(2), :);
        if isempty(P), continue, end
        v = panelXY(2, :) - panelXY(1, :); w = P(:, 1:2) - panelXY(1, :); t = max(0, min(1, (w * v.') / (v * v.')));
        Q = panelXY(1, :) + t .* v; d = vecnorm(P(:, 1:2) - Q, 2, 2);
        % sign: tyre point outboard of the panel (|Y| larger) is clear; inboard = intrusion
        inboard = P(:, 2) < Q(:, 2); d(inboard) = -d(inboard);
        dmin = min(dmin, min(d));
    end
end
end

function H = halfShaftCheck(c, pose, diffOut, hubInset)
ok = pose.valid; WC = pose.WC(ok, :); sp = pose.spin(ok, :);
hub = WC - hubInset * sp;                       % hub flange, inboard of the wheel centre along the spin axis
sh = hub - diffOut; L = vecnorm(sh, 2, 2); u = sh ./ L;
H.length_mm = [min(L) max(L)]; H.plunge_mm = max(L) - min(L);
H.planSweep_deg = max(atan2d(abs(u(:, 1)), abs(u(:, 2))));
H.inboardJoint_deg = max(acosd(abs(u * [0 1 0].')));
H.outboardJoint_deg = max(acosd(abs(sum(u .* sp, 2))));
H.totalJoint_deg = max(acosd(abs(u * [0 1 0].')) + acosd(abs(sum(u .* sp, 2))));
L = cornerLinks(c, pose); dmin = inf; worst = '';
for k = 1:size(L, 1)
    d = segSegDistMoving(L{k, 1}, L{k, 2}, repmat(diffOut, size(L{k, 1}, 1), 1), hub(1:size(L{k, 1}, 1), :)) - 8 - 15;   % arm tube 16 OD, shaft ~30 OD
    [m, i] = min(d); if m < dmin, dmin = m; worst = sprintf('%s (pose %d)', L{k, 3}, i); end
end
H.armClearance_mm = dmin; H.armWorst = worst;
end

function d = segSegDistMoving(A0, A1, B0, B1)
t = linspace(0, 1, 25); d = inf(size(A0, 1), 1);
for i = 1:numel(t)
    P = A0 + (A1 - A0) * t(i);
    v = B1 - B0; w = P - B0; s = max(0, min(1, sum(w .* v, 2) ./ sum(v .* v, 2)));
    Q = B0 + s .* v; d = min(d, vecnorm(P - Q, 2, 2));
end
end
