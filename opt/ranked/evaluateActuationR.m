function [d, g] = evaluateActuationR(c, rp)
%EVALUATEACTUATIONR Pushrod-rocker-damper metrics and constraints (g <= 0)
% of a ranked corner. Motion ratio = damper compression per unit wheel bump.
z = (rp.travelDesign(1):2.5:rp.travelDesign(2)).';
pose = solveTravelR(c, z, 0);
L = pose.damperLength;
mr = -gradient(L, z);
i0 = find(z == 0, 1);
iEnd = [find(z == -25, 1), find(z == 25, 1)];
rideLength = rp.damperLengthExtended - rp.damperRideFraction * rp.damperStroke;
droop = travelAt(flipud(L(1:i0)), flipud(z(1:i0)), rp.damperLengthExtended);
bump = travelAt(L(i0:end), z(i0:end), rp.damperLengthExtended - rp.damperStroke);
d.motionRatio = mr(i0);
d.progression = mr(iEnd(2)) / mr(iEnd(1));
d.usableTravel = bump - droop;
d.droop = -droop;
d.bump = bump;
d.rockerSweep = rad2deg(angleBetween(pose.RD(1,:) - c.rocker.p1, pose.RD(end,:) - c.rocker.p1));
u = (c.rocker.p2 - c.rocker.p1) / norm(c.rocker.p2 - c.rocker.p1);
lever = @(p) norm((p - c.rocker.p1) - ((p - c.rocker.p1) * u.') * u);
pushAngle = asind(abs(unit(c.rocker.pushrod - c.pushrod.outer) * [0 0 1].'));
clearArm = min(segmentDistance(pose.PO, pose.RP, pose.UBJ, c.upper.mf, c.upper.mr));
d.tyreClearance = tyreClearanceR(c, pose, {pose.PO, pose.RP});
n = cross(c.lower.mr - c.lower.mf, c.lower.bj - c.lower.mf);
armOffset = abs((c.pushrod.outer - c.lower.mf) * n.') / norm(n);
inside = [c.rocker.p1; c.rocker.p2; c.rocker.pushrod; c.rocker.damper; c.damper.chassis];
% 4 Nov 2026 (MR003): rocker lever cap and packaging keep-outs, static (ride) position. Points sampled along the rocker
% edges, the damper and the pushrod; boxes = rp.keepOutBoxes {[xmin xmax; ymin ymax; zmin zmax], ...} (pedal box), the rack
% = a cylinder through c.tie.inner and its mirror (radius rp.rackR). Clearance rp.keepOutClearance (team 15 mm).
leverMax = getfield_or(rp, 'rockerLeverMax', inf); cl = getfield_or(rp, 'keepOutClearance', 15);
ko = -1;   % no keep-outs: inactive
kb = getfield_or(rp, 'keepOutBoxes', {});
if ~isempty(kb) || isfield(rp, 'rackR')
    s = linspace(0, 1, 6).';
    seg = @(a, b) a + s .* (b - a);
    P = [seg(c.rocker.p1, c.rocker.pushrod); seg(c.rocker.p1, c.rocker.damper); seg(c.rocker.pushrod, c.rocker.damper); ...
         seg(c.rocker.damper, c.damper.chassis); seg(c.pushrod.outer, c.rocker.pushrod)];
    for b = 1:numel(kb), ko = max(ko, max(cl - boxDistance(P, kb{b}))); end
    if isfield(rp, 'rackR'), ko = max(ko, max(cl + rp.rackR - segDist(P, c.tie.inner, c.tie.inner .* [1 -1 1]))); end
end
levC = [lever(c.rocker.pushrod); lever(c.rocker.damper)] - leverMax; levC(~isfinite(levC)) = -1;   % no cap: inactive (finite g)
% frame-tube clearance and node windows (4 Nov 2026, MR004 pass 2; tests/dev/dev_mr004_stage2b_nodes.m fills them):
%  rp.frameTubes = [ax ay az bx by bz r] rows (the frame macro model's tubes near this axle, for the held wishbones): the
%  pushrod body, the damper body and the rocker arm tips clear every tube SURFACE by the team clearance (rp.keepOutClearance)
%  at droop, ride and bump - nothing else stopped a pushrod passing through a pickup post. Tubes within r + 30 mm of the rocker
%  pivot or the damper eye are those parts' hosts (their tabs are welded to them): the damper body and the rocker tips clear
%  a host by rp.hostClearance (default 5 mm = the 2 mm build tolerance + 3 mm for the damper's swing about its eye).
%  rp.actuationNodes = struct('pivot', K x 3, 'damperChassis', M x 3, 'window', w): the rocker pivot (mid p1-p2) and the
%  damper chassis eye each within w (plan view) of a 3-D node of their host tube, so the bracket load enters a joint instead
%  of bending a span (a tab inside the joint's rigid zone: joining-tube radius + tab half-length ~ 1 OD).
tc = -1; nw = -1;
ft = getfield_or(rp, 'frameTubes', []);
if ~isempty(ft)
    prR = getfield_or(rp, 'pushrodR', 8); dbR = getfield_or(rp, 'damperBodyR', 25); hc = getfield_or(rp, 'hostClearance', 5);
    pm = (c.rocker.p1 + c.rocker.p2) / 2;
    own = segDistM(pm, ft) < ft(:, 7).' + 30 | segDistM(c.damper.chassis, ft) < ft(:, 7).' + 30;   % 1 x nTubes
    for kk = unique([1, i0, numel(z)])
        if ~pose.valid(kk), continue, end
        PO = pose.PO(kk, :); RP = pose.RP(kk, :); RD = pose.RD(kk, :);
        Pp = PO + linspace(0.1, 0.8, 8).' .* (RP - PO);                  % pushrod body (its rocker end is the rocker's)
        Pd = RD + linspace(0.25, 0.75, 5).' .* (c.damper.chassis - RD);  % damper body between the eye ends
        Dp = segDistM(Pp, ft) - ft(:, 7).' - prR; Dd = segDistM(Pd, ft) - ft(:, 7).' - dbR; Dr = segDistM([RP; RD], ft) - ft(:, 7).' - prR;
        tc = max([tc, max(cl - Dp(:)), max(cl - Dd(:, ~own), [], 'all'), max(hc - Dd(:, own), [], 'all'), ...
                  max(cl - Dr(:, ~own), [], 'all'), max(hc - Dr(:, own), [], 'all')]);
    end
end
an = getfield_or(rp, 'actuationNodes', []);
if isstruct(an)
    w = getfield_or(an, 'window', 25.4); pm = (c.rocker.p1 + c.rocker.p2) / 2;
    if ~isempty(getfield_or(an, 'pivot', [])), nw = max(nw, min(vecnorm(an.pivot(:, 1:2) - pm(1:2), 2, 2)) - w); end
    if ~isempty(getfield_or(an, 'damperChassis', [])), nw = max(nw, min(vecnorm(an.damperChassis(:, 1:2) - c.damper.chassis(1:2), 2, 2)) - w); end
end
d.tubeClearanceG = tc; d.nodeWindowG = nw;
% transmission angle (4 Nov 2026 review): the pushrod's and the damper's force lines must stay clear of the rocker pivot over
% the whole travel - effective arm |(r x d) . u| over the geometric arm |r_perp| = sin(mu), mu the transmission angle.
% Norton (Design of Machinery): mu >= 40 deg from toggle. MR004's first rockers ran 16 mm (front) / 37 mm (rear) effective
% pushrod arms - near toggle, hence the 13 kN rear rocker-pivot load the frame FE found.
muMin = getfield_or(rp, 'minTransmissionAngle_deg', 40); sMin = 1;
for kk = find(pose.valid(:)).'
    pr = {pose.RP(kk, :), pose.PO(kk, :); pose.RD(kk, :), c.damper.chassis};
    for q = 1:2
        r = pr{q, 1} - c.rocker.p1; rpp = r - (r * u.') * u; dv = pr{q, 1} - pr{q, 2}; dv = dv / max(norm(dv), eps);
        sMin = min(sMin, abs(dot(cross(r, dv), u)) / max(norm(rpp), eps));
    end
end
d.transmissionAngleMin_deg = asind(min(sMin, 1));
g = [sum(~pose.valid)
     abs(L(i0) - rideLength) - 0.5
     rp.minUsableTravel - d.usableTravel
     20 - d.droop
     25 - d.bump
     1 - d.progression
     d.progression - 1.15
     30 - [lever(c.rocker.pushrod); lever(c.rocker.damper)]
     norm(c.rocker.p2 - c.rocker.p1) - 60
     30 - norm(c.rocker.p2 - c.rocker.p1)
     d.rockerSweep - 70
     25 - pushAngle
     10 - clearArm
     rp.tyreClearance - d.tyreClearance
     armOffset - 30
     cockpitIntrusionR(inside, rp)
     levC
     ko
     tc
     nw
     sind(muMin) - sMin];
end

function d = boxDistance(P, B)
% signed distance from points P (Nx3) to an axis-aligned box B = [lo hi] per row (negative inside)
lo = B(:, 1).'; hi = B(:, 2).';
out = max(max(lo - P, P - hi), 0); d = sqrt(sum(out.^2, 2));
inside = all(P >= lo & P <= hi, 2);
d(inside) = -min(min(P(inside, :) - lo, hi - P(inside, :)), [], 2);
end

function D = segDistM(P, T)
% distance from each point P (n x 3) to each segment T(:, 1:3) -> T(:, 4:6): n x m
A = permute(T(:, 1:3), [3 2 1]); AB = permute(T(:, 4:6) - T(:, 1:3), [3 2 1]);   % 1 x 3 x m
t = min(max(sum((P - A) .* AB, 2) ./ max(sum(AB.^2, 2), eps), 0), 1);              % n x 1 x m
D = permute(sqrt(sum((P - (A + t .* AB)).^2, 2)), [1 3 2]);
end

function d = segDist(P, a, b)
ab = b - a; t = min(max(((P - a) * ab.') / (ab * ab.'), 0), 1);
d = sqrt(sum((P - (a + t .* ab)).^2, 2));
end

function z = travelAt(L, zs, level)
n = find(~isfinite(L), 1) - 1;
if isempty(n), n = numel(L); end
k = find(sign(L(2:n) - level) ~= sign(L(1) - level), 1);
if n < 2
    z = NaN;
elseif isempty(k)
    z = zs(n);
else
    z = zs(k) + (level - L(k)) * (zs(k+1) - zs(k)) / (L(k+1) - L(k));
end
end

function a = angleBetween(u, v)
a = atan2(norm(cross(u, v)), dot(u, v));
end

function v = unit(v)
v = v / norm(v);
end

function d = segmentDistance(a0, a1, bjs, m1, m2)
d = min(segSeg(a0, a1, bjs, repmat(m1, size(bjs, 1), 1)), segSeg(a0, a1, bjs, repmat(m2, size(bjs, 1), 1)));
end

function d = segSeg(p1, q1, p2, q2)
t = reshape(linspace(0, 1, 21), 1, 1, []);
A = p1 + (q1 - p1) .* t;
B = p2 + (q2 - p2) .* permute(t, [1 2 4 3]);
d = min(vecnorm(A - B, 2, 2), [], [3 4]);
end
