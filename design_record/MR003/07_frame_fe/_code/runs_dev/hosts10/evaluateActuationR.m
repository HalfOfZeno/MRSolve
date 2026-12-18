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
isPull = strcmpi(getfield_or(c.pushrod, 'arm', 'lower'), 'upper');   % 17 Nov 2026: pullrod on the upper arm
if isPull, clearArm = min(segmentDistance(pose.PO, pose.RP, pose.LBJ, c.lower.mf, c.lower.mr));   % the rod passes the OTHER arm
else, clearArm = min(segmentDistance(pose.PO, pose.RP, pose.UBJ, c.upper.mf, c.upper.mr)); end
d.tyreClearance = tyreClearanceR(c, pose, {pose.PO, pose.RP});
if isPull, ar = c.upper; else, ar = c.lower; end; n = cross(ar.mr - ar.mf, ar.bj - ar.mf);
armOffset = abs((c.pushrod.outer - ar.mf) * n.') / norm(n);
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
    for b = 1:numel(kb), ko = max(ko, max(cl - koDist(P, kb{b}))); end
    if isfield(rp, 'rackR'), ko = max(ko, max(cl + rp.rackR - pointSegmentDistance(P, c.tie.inner, c.tie.inner .* [1 -1 1]))); end
end
% 17 Nov 2026 (MR003 R03A, user: "fix the diff box assumptions"): rp.keepOutClouds = struct(name, P, r): surface point
% sets (posed diff CAD DVT-DIFF-A-1, driven sprocket disc, chain belt, posed engine STEP cloud) inflated by r; and the
% half shafts + CV boots of rp.halfShaftWindow swept with the wheel. The rocker (r 20), damper body (r 25, TTX25) and
% pushrod (r 8) - part radii of opt/ranked/cornerEnvelopes - clear them by rp.keepOutClearance at droop, ride and bump.
kc = getfield_or(rp, 'keepOutClouds', []); hsK = getfield_or(rp, 'halfShaftWindow', []); koC = -1;
if ~isempty(kc) || isstruct(hsK) || ~isempty(kb)   % hosts7: keep-out BOXES also with part radii over droop / ride / bump
    rR = 20; dR = getfield_or(rp, 'damperBodyR', 25); pR = getfield_or(rp, 'pushrodR', 8); sC = linspace(0, 1, 6).';
    for kk = unique([1, i0, numel(z)])
        if ~pose.valid(kk), continue, end
        RPk = pose.RP(kk, :); RDk = pose.RD(kk, :); POk = pose.PO(kk, :);
        Q = [c.rocker.p1 + sC .* (RPk - c.rocker.p1); c.rocker.p1 + sC .* (RDk - c.rocker.p1); RPk + sC .* (RDk - RPk); ...
             RDk + linspace(0.15, 0.85, 8).' .* (c.damper.chassis - RDk); POk + linspace(0.15, 0.85, 8).' .* (RPk - POk)];
        qr = [repmat(rR, 18, 1); repmat(dR, 8, 1); repmat(pR, 8, 1)];
        for jc = 1:numel(kc)
            Dq = cloudDist(kc(jc).name, kc(jc).P, Q);
            koC = max(koC, max(cl + qr + kc(jc).r - Dq));
        end
        for jb = 1:numel(kb), koC = max(koC, max(cl + qr - koDist(Q, kb{jb}))); end   % 17 Nov: the ride-only axis check let a 25 mm damper body into the pedal box
        if isstruct(hsK)
            Wk = pose.WC(kk, :);
            for ji = 1:size(hsK.pIn, 1)
                P0 = hsK.pIn(ji, :); ux = (Wk - P0) / norm(Wk - P0); P1 = P0 + hsK.bootL * ux;
                koC = max(koC, max(cl + qr + hsK.bootR - ptSegA(Q, P0, P1))); koC = max(koC, max(cl + qr + hsK.shaftR - ptSegA(Q, P1, Wk)));
            end
        end
    end
end
d.keepOutCloudG = koC;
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
% 17 Nov 2026 (MR003 F03A / R03A, SSOT C5 "always use existing nodes"): rp.hostModel rebuilds the frame nodes and tubes
% round this axle from the held corner's own pickups (hostNodeModel), so the tube clearances and the node windows follow
% the pickups instead of a frozen frame. Clearance uses each tube's upsized radius (rHi).
hmA = getfield_or(rp, 'hostModel', []); hN = struct();
if isstruct(hmA), [hN, hT] = hostNodeModel(c, hmA); ft = hT(:, [1:6 8]); end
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
    dm = 1:getfield_or(an, 'dims', 2);        % 17 Nov 2026 (user: "always use existing nodes"): dims 3 = a 3-D window round the node
    if ~isempty(getfield_or(an, 'pivot', [])), nw = max(nw, min(vecnorm(an.pivot(:, dm) - pm(dm), 2, 2)) - w); end
    if ~isempty(getfield_or(an, 'damperChassis', [])), nw = max(nw, min(vecnorm(an.damperChassis(:, dm) - c.damper.chassis(dm), 2, 2)) - w); end
end
d.tubeClearanceG = tc; d.nodeWindowG = nw;
% host-node rows (17 Nov 2026, hostWindowG = the SSOT section 6 node rule): the rocker's two ears on a tube of its pivot
% node, the damper eye on a tube of one of its candidate nodes (rear: CU or CT; front: BX, both eyes on one bracket);
% ears / eyes that share a node with a wishbone tab keep their own clevis: centre spacing >= hm.sepMin (2 ear radii at
% e/D 1.5 on the M8 bolt, SSOT C4, + the ISO 13920 B +-2 of each tab = 28 mm). With hosts the motion-ratio band and the
% rod-end misalignment rows of the hostTab block apply (the solver would otherwise trade the motion ratio for a mount).
hn = zeros(0, 1);
if isstruct(hmA)
    hq = hmA; hq.hostNodes = hmA.hosts.pivot; [gPv, iPv] = hostWindowG(c, hq, hN, 'pivot', [c.rocker.p1; c.rocker.p2], u);
    hq.hostNodes = hmA.hosts.damper; ddA = unit(pose.RD(i0, :) - c.damper.chassis);
    [gDm, iDm] = hostWindowG(c, hq, hN, 'damper', c.damper.chassis, ddA);
    sP = -1; sD = -1; sh = getfield_or(hmA, 'share', struct('node', {}, 'src', {}));
    for js = 1:numel(sh)
        R = ptA(c, sh(js).src);
        if strcmp(sh(js).node, iPv.node), sP = max(sP, hmA.sepMin - min(norm(c.rocker.p1 - R), norm(c.rocker.p2 - R))); end
        if strcmp(sh(js).node, iDm.node), sD = max(sD, hmA.sepMin - norm(c.damper.chassis - R)); end
    end
    mD = -1;
    if getfield_or(hmA, 'mirrorDamper', false)     % both front dampers on one bracket: the bodies clear each other
        dbA = getfield_or(rp, 'damperBodyR', 25); hcA = getfield_or(rp, 'hostClearance', 5);
        for kk = unique([1, i0, numel(z)])
            if ~pose.valid(kk), continue, end
            Pd = pose.RD(kk, :) + linspace(0.25, 1, 7).' .* (c.damper.chassis - pose.RD(kk, :)); Pm = Pd .* [1 -1 1];
            mD = max(mD, 2 * dbA + hcA - min(sqrt(sum((permute(Pd, [1 3 2]) - permute(Pm, [3 1 2])).^2, 3)), [], 'all'));
        end
    end
    mra = getfield_or(rp, 'motionRatioAbs', [0.9 1.3]); mis = getfield_or(rp, 'rodEndMisalign', 14); okp = find(pose.valid);
    vP = pose.RP(okp, :) - pose.PO(okp, :); vD = c.damper.chassis - pose.RD(okp, :);
    aP = max(asind(abs((vP ./ vecnorm(vP, 2, 2)) * u.'))); aD = max(asind(abs((vD ./ vecnorm(vD, 2, 2)) * u.')));
    d.pushrodOutOfPlane_deg = aP; d.damperOutOfPlane_deg = aD;
    d.hostPivot = iPv; d.hostDamper = iDm; d.hostWindowPivot = gPv; d.hostWindowDamper = gDm;
    hn = [gPv; gDm; sP; sD; mD; mra(1) - abs(d.motionRatio); abs(d.motionRatio) - mra(2); aP - mis; aD - mis];
end
% host tabs (6 Nov 2026, MR002F team wireframe): rp.hostTab = [lo hi], tube SURFACE to bolt centre, mm (buildTolerance().tab,
% MM-5 head R 11.1 + 6 mm weld toe .. 23). With rp.frameTubes set, the rocker pivot's clevis plane (normal = the pivot axis,
% through the bearing mid-point - the ears lie in it) must cut a frame tube lo..hi from the bolt, and the damper chassis eye
% must be lo..hi from the nearest tube surface, that tube BEHIND the eye (on the far side from the damper body, so the
% damper never sweeps into its own host). Nearest wins: a tube closer than lo is a violation, not ignored.
hb = -ones(8, 1); htw = getfield_or(rp, 'hostTab', []); d.hostTabPivot = NaN; d.hostTabDamper = NaN;
if ~isempty(htw) && ~isempty(ft)
    pmh = (c.rocker.p1 + c.rocker.p2) / 2; dpv = inf;
    for kh = 1:size(ft, 1)
        ah = ft(kh, 1:3); bh = ft(kh, 4:6); dah = (ah - pmh) * u.'; dbh = (bh - pmh) * u.';
        if dah * dbh <= 0 && abs(dah - dbh) > 1e-9, qh = ah + dah / (dah - dbh) * (bh - ah); dpv = min(dpv, norm(qh - pmh) - ft(kh, 7)); end
    end
    eh = c.damper.chassis; ddh = unit(pose.RD(i0, :) - eh); deh = inf;
    for kh = 1:size(ft, 1)
        ah = ft(kh, 1:3); wh = ft(kh, 4:6) - ah; th = max(0, min(1, ((eh - ah) * wh.') / (wh * wh.'))); fh = ah + th * wh;
        if (fh - eh) * ddh.' <= 0, deh = min(deh, norm(fh - eh) - ft(kh, 7)); end
    end
    d.hostTabPivot = dpv; d.hostTabDamper = deh;
    if isfinite(dpv), hb(1:2) = [htw(1) - dpv; dpv - htw(2)]; else, hb(1:2) = 100; end
    if isfinite(deh), hb(3:4) = [htw(1) - deh; deh - htw(2)]; else, hb(3:4) = 100; end
    % with hosts the solver will trade the motion ratio for a mount (r76: MR 0.06 on the bulkhead) - the kinematicTargets band
    % |MR| 0.9-1.3 becomes a hard row here (spring catalogue / wheel-rate match needs it)
    mra = getfield_or(rp, 'motionRatioAbs', [0.9 1.3]); hb = [hb; mra(1) - abs(d.motionRatio); abs(d.motionRatio) - mra(2)];
    % pushrod / damper force lines within the rod-end misalignment of the rocker plane over the travel (Aurora MM-5T: 14 deg,
    % applied.com, 6 Nov 2026) - beyond it the rod end binds, and the force component along the pivot axis only loads the bearings
    mis = getfield_or(rp, 'rodEndMisalign', 14); okp = find(pose.valid);
    vP = pose.RP(okp, :) - pose.PO(okp, :); vD = eh - pose.RD(okp, :);
    aP = max(asind(abs((vP ./ vecnorm(vP, 2, 2)) * u.'))); aD = max(asind(abs((vD ./ vecnorm(vD, 2, 2)) * u.')));
    d.pushrodOutOfPlane_deg = aP; d.damperOutOfPlane_deg = aD; hb = [hb; aP - mis; aD - mis];
end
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
% rocker flatness (5 Nov 2026, MR002F review): the solve treated the rocker as any rigid body on its axis, and MR002F's
% pushrod ends landed 95 / 106 mm along the pivot axis from the bearing mid-plane, outside the 40 mm bearing span - a
% load outside the span of a shaft on two bearings multiplies the reactions by (1 + a / L) (statics), so the pivot
% bearings carried ~2.4-3.6x the pushrod force. rp.rockerPlanar = true keeps the pushrod and damper attachments
% within the bearing span (|axial offset| <= |p2 - p1| / 2): the bearings then share the load (reactions <= F)
pl = -1; pm = (c.rocker.p1 + c.rocker.p2) / 2;
d.rockerAxialOffset = max(abs([(c.rocker.pushrod - pm) * u.'; (c.rocker.damper - pm) * u.']));
if getfield_or(rp, 'rockerPlanar', false), pl = d.rockerAxialOffset - norm(c.rocker.p2 - c.rocker.p1) / 2; end
% rocker pivot load ratio (18 Nov 2026, R06A, shadow hosts10; frame load audit r0: the R05A rear pivot carried 2.8-3.2 x the
% wheel load). Statics of the massless rocker at every valid pose, per unit vertical wheel load W: virtual work gives the damper
% force F_d = W / |MR|; moments about the pivot axis u give the rod force F_p m_p + F_d m_d = 0 with m = (r x e) . u (signed, so a
% pullrod comes out negative = tension); pivot reaction = |F_p e_p + F_d e_d|. e_p = rod line outer -> rocker, e_d = damper line
% chassis eye -> rocker (a compressed damper pushes the rocker away from its eye). rp.pivotLoadRatioMax caps the worst pose.
plrMax = getfield_or(rp, 'pivotLoadRatioMax', inf); rho = NaN(numel(z), 1);
for kk = find(pose.valid(:)).'
    eP = unit(pose.RP(kk, :) - pose.PO(kk, :)); eD = unit(pose.RD(kk, :) - c.damper.chassis);
    mP = dot(cross(pose.RP(kk, :) - c.rocker.p1, eP), u); mD = dot(cross(pose.RD(kk, :) - c.rocker.p1, eD), u);
    if abs(mP) < 1e-6, mP = 1e-6; end
    Fd = 1 / max(abs(mr(kk)), 1e-6); Fp = -Fd * mD / mP;
    rho(kk) = norm(Fp * eP + Fd * eD); if kk == i0, d.pushrodLoadRatio = Fp; d.damperLoadRatio = Fd; end
end
d.pivotLoadRatio = max(rho); d.pivotLoadRatioRide = rho(i0); plr = -1;
if isfinite(plrMax), plr = d.pivotLoadRatio - plrMax; end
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
     koC
     tc
     nw
     sind(muMin) - sMin
     pl
     hb
     hn
     plr];
g(isnan(g) | g == inf) = 1e3; g(g == -inf) = -1e3;   % 17 Nov 2026: never NaN / inf (lexOptimize SQP)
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

function p = ptA(c, src)
f = strsplit(src, '.'); p = c.(f{1}).(f{2});
end

function d = ptSegA(P, a, b)
u = b - a; t = max(0, min(1, ((P - a) * u.') / (u * u.'))); d = vecnorm(P - (a + t .* u), 2, 2);
end



function d = koDist(P, B)
% keep-out distance: axis-aligned box [lo hi] (3x2) or a convex X-Z prism struct (type prismXZ: poly K x 2 [X Z], y [lo hi])
if ~isstruct(B), d = boxDistance(P, B); return, end
V = B.poly; K = size(V, 1); xz = P(:, [1 3]); dmin = inf(size(P, 1), 1); sg = zeros(size(P, 1), K);
for k = 1:K
    a = V(k, :); b = V(mod(k, K) + 1, :); ab = b - a; t = min(max(((xz - a) * ab.') / (ab * ab.'), 0), 1);
    dmin = min(dmin, sqrt(sum((xz - (a + t .* ab)).^2, 2))); sg(:, k) = ab(1) * (xz(:, 2) - a(2)) - ab(2) * (xz(:, 1) - a(1));
end
in2 = all(sg >= 0, 2) | all(sg <= 0, 2); s2 = dmin; s2(in2) = -dmin(in2); dy = max(B.y(1) - P(:, 2), P(:, 2) - B.y(2));
d = sqrt(max(s2, 0).^2 + max(dy, 0).^2); ins = s2 < 0 & dy < 0; d(ins) = max(s2(ins), dy(ins));
end
