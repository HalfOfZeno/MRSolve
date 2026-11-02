% dev_mr002_tab_check (2 Nov 2026): packaging checks of the tabbed MR002 (front = reports/MR002 geometry, rear =
% reports/MR002_tab re-solve) against the rev B frame tubes (reports/MR002_tab/tubes_B.csv). Read-only.
% Arm legs are checked from 40 mm past the pickup (rod end + tab zone) to 85 % of their length.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
B = load(fullfile(root, 'reports', 'MR002_tab', 'MR002_tab_rear.mat'));
car = carMR002(); car.chassis.rearPostX_mm = 1720; car.geometry.hpRear = B.hpRear; car = carDerive(car, 'standard', true);
rpF = rankedParams(car, 'front'); rpR = rankedParams(car, 'rear');
cF = hpToCorner(car.geometry.hpFront, rpF, 'front'); cR = hpToCorner(car.geometry.hpRear, rpR, 'rear');
zF = (rpF.travelDesign(1):5:rpF.travelDesign(2)).'; zR = (rpR.travelDesign(1):5:rpR.travelDesign(2)).';
rack = linspace(-rpF.rackTravel/2, rpF.rackTravel/2, 7);
pF = solveTravelR(cF, zF, rack); pR = solveTravelR(cR, zR, 0);
fid = fopen(fullfile(root, 'reports', 'MR002_tab', 'tubes_B.csv')); C = textscan(fid, '%s %f %f %f %f %f %f %f', 'Delimiter', ','); fclose(fid);
nT = numel(C{1}); names = C{1}; A0 = [C{2} C{3} C{4}]; A1 = [C{5} C{6} C{7}]; rad = C{8};
linksF = cornerLinks(cF, pF); linksR = cornerLinks(cR, pR);
fprintf('ARM-LEG vs FRAME-TUBE clearance [mm] (leg from 40 mm past the pickup to 85%%; tube radius + 8 mm arm tube radius subtracted)\n');
for ax = 1:2
    if ax == 1, L = linksF; lab = 'FRONT'; else, L = linksR; lab = 'REAR'; end
    for k = 1:size(L, 1)
        best = inf; bn = '';
        for t = 1:nT
            d = legTubeDist(L{k, 1}, L{k, 2}, A0(t, :), A1(t, :), 40) - rad(t) - 8;
            [m, ~] = min(d); if m < best, best = m; bn = names{t}; end
        end
        fprintf('  %-5s %-17s min %7.1f mm  (tube %s)\n', lab, L{k, 3}, best, bn);
    end
end
[dm, wr] = deal(inf, ''); 
Lall = [linksF; linksR];
for k = 1:size(Lall, 1)
    for t = 1:nT
        d = legTubeDist(Lall{k, 1}, Lall{k, 2}, A0(t, :), A1(t, :), 40) - rad(t) - 8; m = min(d);
        if m < dm, dm = m; wr = sprintf('%s vs %s', Lall{k, 3}, names{t}); end
    end
end
fprintf('WORST arm-to-tube clearance (tabbed): %.1f mm  [%s]\n', dm, wr);
hs = halfShaftCheck(cR, pR, [1712 150 car.geometry.hpRear.wheel.center0(3)], 60);
fprintf('half-shaft: length %s plunge %.1f, plan sweep %.1f deg, inboard joint %.1f deg, outboard %.1f deg, total %.1f deg, arm clearance %.1f mm (%s)\n', mat2str(hs.length_mm, 5), hs.plunge_mm, hs.planSweep_deg, hs.inboardJoint_deg, hs.outboardJoint_deg, hs.totalJoint_deg, hs.armClearance_mm, hs.armWorst);
fprintf('tyre vs side panel (front, panel -330/190 -> 416/191.5): %.1f mm\n', tyrePanelClearance(cF, pF, [-330 190; 416 191.5], [75 420]));
O = load(fullfile(root, 'reports', 'MR002', 'MR002_checks.mat'));
fprintf('PREVIOUS MR002 (no tabs): arm-tube min %.1f (%s); tyre/panel %.1f; half-shaft total joint %.1f deg, arm clearance %.1f mm\n', O.chk.armTubeMin_mm, O.chk.armTubeWorst, O.chk.tyreSidePanelMin_mm, O.chk.halfShaft.totalJoint_deg, O.chk.halfShaft.armClearance_mm);
fprintf('TAB CHECK DONE\n');

function d = legTubeDist(A0, A1, B0, B1, skipmm)
% min distance from each pose's leg A0->A1 (N x 3 each) to the segment B0->B1, sampled from skipmm past A0 to 85 %
n = size(A0, 1); len = vecnorm(A1 - A0, 2, 2); d = inf(n, 1);
for s = linspace(0, 1, 30)
    t = (skipmm ./ len) + (0.85 - skipmm ./ len) * s;
    P = A0 + (A1 - A0) .* t;
    v = B1 - B0; w = P - B0; u = max(0, min(1, (w * v.') / (v * v.')));
    Q = B0 + u .* v; d = min(d, vecnorm(P - Q, 2, 2));
end
end

function L = cornerLinks(c, pose)
% n x 2 cell of segment end points over poses: upper/lower arm legs, tie rod
L = {pose.UBJ, repmat(c.upper.mf, size(pose.UBJ, 1), 1), 'upper front leg'; pose.UBJ, repmat(c.upper.mr, size(pose.UBJ, 1), 1), 'upper rear leg'; ...
     pose.LBJ, repmat(c.lower.mf, size(pose.LBJ, 1), 1), 'lower front leg'; pose.LBJ, repmat(c.lower.mr, size(pose.LBJ, 1), 1), 'lower rear leg'; ...
     pose.TRO, pose.TRI, 'tie / toe rod'};
ok = pose.valid;
for k = 1:size(L, 1), L{k, 1} = L{k, 1}(ok, :); L{k, 2} = L{k, 2}(ok, :); end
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

