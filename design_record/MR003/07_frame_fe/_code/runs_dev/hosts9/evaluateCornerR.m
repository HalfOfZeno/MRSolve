function [d, g] = evaluateCornerR(c, rp)
%EVALUATECORNERR Design metrics d and constraint values g (feasible when
% every g <= 0) for one ranked left corner over heave, roll and steer.
% Anti-dive assumes outboard front brakes (contact-patch line); anti-squat
% assumes inboard rear drive (wheel-centre line). Roll camber coefficient:
% camber to ground per degree of body roll (1 = wheel rigid to body).
% Caster, KPI, scrub, trail and anti-geometry are held inside broad
% plausibility envelopes at every stage so early stages cannot wander into
% unbuildable geometry; rankedTargets then refines them. Front trail is held
% positive throughout (steering self-centring) and the outer wheel must
% reach the hairpin steer (rules/hairpinSteerNeed.m, D.11.1.1.d).
isFront = strcmp(c.axle, 'front');
track = rp.trackRear;
if isFront, track = rp.trackFront; end
rollDeg = 1;
zRoll = track/2 * tand(rollDeg);
z = [(rp.travelDesign(1):5:rp.travelDesign(2)).'; -zRoll; zRoll];
heave = solveTravelR(c, z, 0);
mh = cornerMetricsR(c, heave);
i0 = find(z == 0, 1);
in25 = abs(z) <= 25;
[iDn, iUp] = deal(numel(z) - 1, numel(z));
d.rcHeight = mh.rcHeight(i0);
d.rcMigration = rms(mh.rcHeight(in25) - d.rcHeight);
d.camberGain = (mh.camber(iUp) - mh.camber(iDn)) / (2*zRoll);
d.rollCamber = 1 + (mh.camber(iUp) - mh.camber(iDn)) / (2*rollDeg);
d.bumpSteer = rms(mh.toe(in25) - mh.toe(i0));
d.heaveCamber = max(abs(mh.camber(abs(z) == 25) - mh.camber(i0)));
d.caster = mh.caster(i0);
d.kpi = mh.kpi(i0);
d.scrub = mh.scrub(i0);
d.trail = mh.trail(i0);
if isFront
    d.anti = 100 * mh.svSlopeCP(i0) * rp.wheelbase / rp.cgHeight * rp.frontBrakeBias;
else
    d.anti = -100 * mh.svSlopeWC(i0) * rp.wheelbase / rp.cgHeight;
end
d.kingpinLength = norm(c.upper.bj - c.lower.bj);
d.apex = [apexAngle(c.upper), apexAngle(c.lower)];
d.pivotInclination = [inclination(c.upper), inclination(c.lower)];
poses = heave;
if isFront
    rack = linspace(-rp.rackTravel/2, rp.rackTravel/2, 9);
    steer = solveTravelR(c, [rp.travelDesign(1); 0; rp.travelDesign(2)], rack);
    ms = cornerMetricsR(c, steer);
    toe = ms.toe(steer.targetTravel == 0);
    % 17 Nov 2026 (ledger L-S7-steerSense): the rack sense follows the steering arm. A rear-steer arm (tie rod behind the
    % axle) toes the left wheel IN for rack +Y; a front-steer arm toes it OUT. Which way the rack runs for a given
    % steering-wheel turn is a mounting choice (the rack end for end, the pinion re-clocked toward the column), so the
    % lock rows read the geometry's own sense: mirror the rack axis when the toe slope at the centre is negative. Before
    % this the rows assumed rear steer: MR003's F02C (front-steer seed) scored its INNER lock (-20.8 deg) as the outer lock
    % and the 42.5 row pinned the minimax; F02B could not leave rear steer (rack >= 126 mm ahead of the axle -> tie rod
    % >= 21 deg). F02D (20261117T001344_351310) with this fix: feasible, front steer.
    nr = numel(toe); ic = (nr + 1) / 2; sense = sign(toe(min(nr, ic + 1)) - toe(max(1, ic - 1)));
    if ~isfinite(sense) || sense == 0, sense = 1; end
    if sense < 0, toe = flipud(toe(:)); end
    d.steerSense = sense;                         % +1 rear steer, -1 front steer
    left = rack < 0;
    inner = -toe(left);
    outer = flipud(toe(~left & rack ~= 0));
    idealInner = atand(1 ./ (cotd(outer) - rp.trackFront / rp.wheelbase));
    d.ackermann = 100 * mean((inner - outer) ./ (idealInner - outer));
    d.outerLock = toe(end);
    d.innerLock = -toe(1);
    poses = mergePoses(heave, steer);
end
links = {poses.UBJ, c.upper.mf; poses.UBJ, c.upper.mr; poses.LBJ, c.lower.mf; ...
         poses.LBJ, c.lower.mr; poses.TRO, poses.TRI};
d.tyreClearance = tyreClearanceR(c, poses, links);
% cranked rear legs (5 Nov 2026, MR002F): rp.rearLegBend mm of offset away from the tyre on the two REAR legs (links 2, 4)
bend = getfield_or(rp, 'rearLegBend', 0);
if isFront && bend > 0
    d.tyreClearance = min(tyreClearanceR(c, poses, links([1 3 5], :)), tyreClearanceR(c, poses, links([2 4], :)) + bend);
end
d.groundClearance = groundClearance(c, poses);
% 17 Nov 2026 (user): FS T 2.2.1 is a STATIC rule (30 mm, + the ISO 13920 B pickup tolerance in rp.minGroundClearance):
% the row now reads the static pose; the all-pose value stays as a metric
i0g = find(z == 0, 1); cpS = heave.WC(i0g, 3) - c.wheel.radius;
d.groundClearanceStatic = min([heave.UBJ(i0g, 3), heave.LBJ(i0g, 3), heave.TRO(i0g, 3), heave.TRI(i0g, 3), c.upper.mf(3), c.upper.mr(3), c.lower.mf(3), c.lower.mr(3)] - cpS);
rim = @(p) radialAxial(p, c.wheel.center, c.wheel.spin);
[rU, aU] = rim(c.upper.bj);
[rL, aL] = rim(c.lower.bj);
[rT, aT] = rim(c.tie.outer);
uprightR = [rU rL rT] - (c.wheel.rimRadius - 20);
% 17 Nov 2026: and no closer to the spin axis than the hub / bearing housing (+ the outboard CV at the rear) allows:
% rp.uprightRadiusMin (car.geometry.uprightRadiusMin_mm; 0 = off). Step 7 on lmopt15 put the rear LBJ at r 48.7 mm,
% inside the 32008 bearing housing (r ~40) + the ball-joint housing (~15)
rMin = getfield_or(rp, 'uprightRadiusMin', 0); if rMin > 0, uprightR = [uprightR, rMin - [rU rL rT]]; end   % rows only when set (keeps the reproduce count)
% 16 Nov 2026: the inboard limit is the brake's when the car carries one (rankedParams uprightAxialMin: chassis/upright/
% brakeStack's uprightAxialMax - the ball joints / steering arm stay inboard of the rotor for every supported rim)
uprightA = [[aU aL aT] + getfield_or(rp, 'uprightAxialMin', 20), -([aU aL aT] + c.wheel.width/2 + 40)];
g = [sum(~poses.valid)
     rp.apexAngleRange(1) - d.apex(:)
     d.apex(:) - rp.apexAngleRange(2)
     c.upper.mf(1) - c.upper.mr(1) + getfield_or(rp, 'legOrderMin', 50)
     c.lower.mf(1) - c.lower.mr(1) + getfield_or(rp, 'legOrderMin', 50)
     abs(d.pivotInclination(:)) - rp.maxPivotInclination
     uprightR(:)
     uprightA(:)
     rp.kingpinLengthMin - d.kingpinLength
     abs([d.caster; d.kpi] - 5) - 10
     abs([d.scrub; d.trail]) - 60
     abs(d.anti - 30) - 50
     d.heaveCamber - rp.maxHeaveCamber
     rp.tyreClearance - d.tyreClearance
     rp.minGroundClearance - d.groundClearanceStatic
     cockpitIntrusionR([c.upper.mf; c.upper.mr; c.lower.mf; c.lower.mr; c.tie.inner], rp)];
if isFront
    g = [g; rp.hairpinOuterSteer - d.outerLock; -d.trail];
end
% pickup ON its post (4 Nov 2026, MR004 frame FE): rp.lowerMfFloorLine = [xA zA xB zB], the side-view centreline of the rail
% the lower front-leg post stands on. lower.mf at or above the rail at its own X, so the tab leaves the vertical post along
% the link instead of hanging under the rail: MR003's FLFAI hung 40 mm under the lower FBHS and its 6.4 kN put 256 N m of
% torsion into that rail (frameFE, 84 MPa shear on 1.25 x 0.083).
fl = getfield_or(rp, 'lowerMfFloorLine', []);
if numel(fl) == 4
    g = [g; fl(2) + (fl(4) - fl(2)) * (c.lower.mf(1) - fl(1)) / (fl(3) - fl(1)) - c.lower.mf(3)];
end
% hoop couplings (5 Nov 2026, MR006 - team process: the suspension AXES define the stations, the frame follows them):
% rp.hoopCoupling = struct('tol', mm, 'lean', deg). Front: FURAI (upper.mr) and FLRAI (lower.mr) on ONE vertical Front Hoop
% plane (same X). Rear: RUFAI (upper.mf) and RLFAI (lower.mf) on the Main Hoop plane leaned 'lean' deg rearward
% (X_RUFAI - X_RLFAI = (Z_RUFAI - Z_RLFAI) tan(lean)); RURAI (upper.mr) and RLRAI (lower.mr) on one vertical rear post
% (same X) that carries the Main Hoop brace and the diff. The Z bands (USIS / hoop base) and the X ranges come in as
% per-point boxes (rp.cornerBox). tol = the ISO 13920 class B build tolerance the team uses (+-2 mm).
hc = getfield_or(rp, 'hoopCoupling', []);
if isstruct(hc)
    if isFront
        g = [g; abs(c.upper.mr(1) - c.lower.mr(1)) - hc.tol];
    else
        % 17 Nov 2026 (user, MR003 R03A): RUFAI / RLFAI need not share a vertical (or leaned) plane - each is its own
        % cage node; hc.frontPlane = false drops the row (the rear post pair below stays)
        if getfield_or(hc, 'frontPlane', true), g = [g; abs((c.upper.mf(1) - c.lower.mf(1)) - (c.upper.mf(3) - c.lower.mf(3)) * tand(hc.lean)) - hc.tol]; end
        if getfield_or(hc, 'post', true), g = [g; abs(c.upper.mr(1) - c.lower.mr(1)) - hc.tol]; end   % 17 Nov (user): optional
    end
end
% toe-link post (5 Nov 2026, MR002F review): the post stands on the rear lower rail at X = RTLI_X (frameMacroModel), the
% rail runs (x0, y0) -> (x1, y1) in plan view. The toe-link tab must reach from the post SURFACE to the pickup inside the
% team tab window: r + tab(1) <= side * (Y_RTLI - railY(X_RTLI)) <= r + tab(2), side +1 outboard / -1 inboard. Without it
% MR002F's solve left RTLI 8 mm from the post axis (inside the tube).
tp = getfield_or(rp, 'toeLinkPost', []);
if isstruct(tp) && ~isFront
    yr = tp.y0 + (tp.y1 - tp.y0) * (c.tie.inner(1) - tp.x0) / (tp.x1 - tp.x0); dy = tp.side * (c.tie.inner(2) - yr);
    g = [g; (tp.r + tp.tab(1)) - dy; dy - (tp.r + tp.tab(2))];
end
% 17 Nov 2026: rack tie-rod angle. NARRco Mk II (the team's 14.4 T13): at most 10 deg between the tie rod and the rack
% axis, 0 +- 5 recommended (off-axis load <= 934 N per side). MR002G's front tie rod ran at ~55 deg. Every pose (heave,
% roll, steer). rp.tieRodAngleMax (car.steering.tieRodAngleMax_deg; inf = off, the reproduce count is unchanged).
tm = getfield_or(rp, 'tieRodAngleMax', inf);
if isFront && isfinite(tm)
    vt = poses.TRO - poses.TRI; vt = vt ./ max(vecnorm(vt, 2, 2), eps);
    d.tieRodAngle = max(acosd(min(abs(vt(:, 2)), 1)));
    g = [g; d.tieRodAngle - tm];
end
% steering / toe link axial load per unit lateral tyre force (2 Nov 2026,
% MR003: MR002E's rear went to 3.0 kN per kN because nothing priced it)
d.toeLinkRatio = toeLinkRatio(c);
mx = getfield_or(rp, 'maxToeLinkRatio', inf);
if isfinite(mx), g = [g; d.toeLinkRatio - mx]; end
% hosts9 (17 Nov 2026, frame strength screen): R04C put the rear toe link 15 mm from the kingpin axis (toe-link ratio 3.44 N/N,
% 9.3 kN in the link under traction, toe compliance 6.3 deg/kN; MR002G: 120 mm, 0.51, 0.10) - the ratio row above was unpriced.
% Row: the toe link's moment arm about the kingpin axis (distance between the two lines) >= rp.toeArmMin (rear).
kq = (c.upper.bj - c.lower.bj) / norm(c.upper.bj - c.lower.bj); tq = (c.tie.inner - c.tie.outer) / norm(c.tie.inner - c.tie.outer); nq = cross(kq, tq);
d.toeArm = abs((c.tie.outer - c.lower.bj) * nq.') / max(norm(nq), 1e-9);
tam = getfield_or(rp, 'toeArmMin', 0); if tam > 0 && ~isFront, g = [g; tam - d.toeArm]; end
% 17 Nov 2026 (MR003 R03A; SSOT C5, user: "rear toe link onto an RLRAI (PB) tab"): the toe-link inner on a tab of the
% RLRAI node, which moves with RLRAI (hostNodeModel): hostWindowG node rule + its own clevis clear of the RLRAI tab
% (centre spacing >= rp.hostModel.sepMin). rp.hostModel.hosts.toe = {'PB'}.
hmC = getfield_or(rp, 'hostModel', []); hNc = [];
if isstruct(hmC) && ~isFront && isfield(hmC.hosts, 'toe')
    hNc = hostNodeModel(c, hmC); hq = hmC; hq.hostNodes = hmC.hosts.toe;
    [gT, iT] = hostWindowG(c, hq, hNc, 'point', c.tie.inner, []); sT = -1;
    sh = getfield_or(hmC, 'share', struct('node', {}, 'src', {}));
    for js = 1:numel(sh), if strcmp(sh(js).node, iT.node), f2 = strsplit(sh(js).src, '.'); sT = max(sT, hmC.sepMin - norm(c.tie.inner - c.(f2{1}).(f2{2}))); end, end
    % the toe link itself clears every frame tube round the axle (link r 9.5 = cornerEnvelopes' tie radius; clearance
    % rp.keepOutClearance = 15 + ISO 13920 B 2) over every pose, except its first 30 mm (rod end + clevis on the host)
    [~, hTc] = hostNodeModel(c, hmC); rl = 9.5; kc = getfield_or(rp, 'keepOutClearance', 17); gL = -inf;
    for kp = find(poses.valid(:)).'
        a0 = poses.TRI(kp, :); b0 = poses.TRO(kp, :); a1 = a0 + 30 * (b0 - a0) / norm(b0 - a0);
        for jt = 1:size(hTc, 1), gL = max(gL, rl + hTc(jt, 8) + kc - segSegDist(a1, b0, hTc(jt, 1:3), hTc(jt, 4:6))); end
    end
    d.toeLinkTubeClear = -gL;
    d.toeHostWindow = gT; d.toeHost = iT; g = [g; gT; sT; gL];
end
% 17 Nov 2026 (MR003 R03A; frame r3 status section 8.2: the CV boots hit the cage rails by 29 mm): the half shaft passes
% through the side bay of the rear cage, whose tubes follow the pickups. rp.halfShaftWindow: .pIn [n x 3] inboard CV
% centres mirrored to the left (left and right diff flanges, team CAD DVT-DIFF-A-1, + 25 mm: the frame workstream's
% boot model, r3Inputs), .bootR / .bootL (45 / 80: the boot from the CV centre), .shaftR 15, .clear (15 + 2 ISO 13920 B),
% .tubes {a, b} names in rp.hostModel, radius each tube's rHi. Every heave / roll pose; outboard joint at the wheel
% centre (cvPosesR default). g = the worst (part radius + tube radius + clear - centreline distance).
hs = getfield_or(rp, 'halfShaftWindow', []);
if isstruct(hs) && ~isFront
    if isempty(hNc), hNc = hostNodeModel(c, rp.hostModel); end
    tn = hs.tubes; tR = zeros(size(tn, 1), 1); A = zeros(size(tn, 1), 3); Bq = A;
    for jt = 1:size(tn, 1)
        A(jt, :) = hNc.(tn{jt, 1}); Bq(jt, :) = hNc.(tn{jt, 2});
        it = find(strcmp({rp.hostModel.tubes.a}, tn{jt, 1}) & strcmp({rp.hostModel.tubes.b}, tn{jt, 2}), 1); tR(jt) = rp.hostModel.tubes(it).rHi;
    end
    gw = -inf; ok = find(poses.valid(:)).';
    for kp = ok
        W = poses.WC(kp, :);
        for ji = 1:size(hs.pIn, 1)
            P0 = hs.pIn(ji, :); ux = (W - P0) / norm(W - P0); P1 = P0 + hs.bootL * ux;
            for jt = 1:size(tn, 1)
                gw = max(gw, max(hs.bootR + tR(jt) + hs.clear - segSegDist(P0, P1, A(jt, :), Bq(jt, :)), ...
                                 hs.shaftR + tR(jt) + hs.clear - segSegDist(P1, W, A(jt, :), Bq(jt, :))));
            end
        end
    end
    if isempty(ok), gw = 100; end
    d.halfShaftWindow = -gw; g = [g; gw];
end
% 17 Nov 2026: a non-finite row is a large violation, never NaN (lexOptimize's SQP cannot start from NaN)
% 17 Nov 2026 (MR003 R03A): the half-shaft joints as ROWS (they were only a gate after the solve: the R03A seed had
% outboard 25.3 deg, plunge -19.4 / +16.6). Same maths as opt/ranked/cvPosesR (inboard vs car Y, outboard vs the wheel
% spin axis, plunge = length change, outboard joint at the wheel centre) for each inboard CV of rp.halfShaftWindow
% (left and the mirrored right), every heave / roll pose; limits SSOT I4 (articulation <= 11 design, plunge +-12) with the
% ISO 13920 B mount tolerance (tm = 2 x 2 mm: atan(tm / L) on the angle, tm on the plunge), as stageCorners' gate.
if isstruct(hs) && ~isFront && isfield(poses, 'spin')
    cvA = getfield_or(hs, 'articulationMax', 11); cvP = getfield_or(hs, 'plungeMax', 12); tm = 2 * 2; ok = poses.valid(:);
    i0c = find(z == 0, 1); gi = -inf; go = -inf; gp = -inf; dI = 0; dO = 0; dP = 0;
    sp = poses.spin(ok, :) ./ vecnorm(poses.spin(ok, :), 2, 2); sp = sp .* sign(sp(:, 2)); W = poses.WC(ok, :);
    for ji = 1:size(hs.pIn, 1)
        sv = W - hs.pIn(ji, :); Lc = vecnorm(sv, 2, 2); u = sv ./ Lc; L0 = norm(heave.WC(i0c, :) - hs.pIn(ji, :));
        aI = max(acosd(min(abs(u(:, 2)), 1))); aO = max(acosd(min(abs(sum(u .* sp, 2)), 1))); pl = max(abs(Lc - L0));
        ta = atand(tm / L0); gi = max(gi, aI + ta - cvA); go = max(go, aO + ta - cvA); gp = max(gp, pl + tm - cvP);
        dI = max(dI, aI); dO = max(dO, aO); dP = max(dP, pl);
    end
    if ~any(ok), [gi, go, gp] = deal(100); end
    d.cvInboard = dI; d.cvOutboard = dO; d.cvPlunge = dP; g = [g; gi; go; gp];
end
% 17 Nov 2026 (user: "space for undertray + diffuser"): rp.floorSpace = struct('zf', [z0 slope] floor underside plane in the
% chassis frame (aero r1 section 6: Z = 35 + 10 X / 1550, the SSOT placeholders), 'panel' 8 (sandwich), 'clear' 17, and for
% the rear 'roof' = [x0 a1 x1 a2 ylo yhi]: the diffuser outer-channel roof rising a1 deg from x0, a2 deg after x1, over
% ylo <= |Y| <= yhi (aero r1: 8 deg from 1290, ~18 deg from 1660, |Y| 150-485). Rows: no suspension point below the floor
% underside at any pose; the rear lower legs and toe link (r 9.5) clear the roof top by clear over every pose.
fs = getfield_or(rp, 'floorSpace', []);
if isstruct(fs)
    zf = @(x) fs.zf(1) + fs.zf(2) * x; okp = find(poses.valid(:)).'; gF = -inf; gR = -inf;
    for kp = okp
        Pp = [poses.UBJ(kp, :); poses.LBJ(kp, :); poses.TRO(kp, :); poses.TRI(kp, :)]; gF = max(gF, max(zf(Pp(:, 1)) - Pp(:, 3)));
        if ~isFront && isfield(fs, 'roof')
            q = fs.roof; sL = linspace(0, 1, 9).';
            S1 = [poses.LBJ(kp, :) + sL .* (c.lower.mf - poses.LBJ(kp, :)); poses.LBJ(kp, :) + sL .* (c.lower.mr - poses.LBJ(kp, :)); poses.TRO(kp, :) + sL .* (poses.TRI(kp, :) - poses.TRO(kp, :))];
            in = S1(:, 1) >= q(1) & abs(S1(:, 2)) >= q(5) & abs(S1(:, 2)) <= q(6);
            if any(in)
                X = S1(in, 1); zr = zf(q(1)) + fs.panel + tand(q(2)) * (min(X, q(3)) - q(1)) + tand(q(4)) * max(X - q(3), 0);
                gR = max(gR, max(zr + fs.clear + 9.5 - S1(in, 3)));
            end
        end
    end
    if isempty(okp), gF = 100; end
    d.floorClear = -gF; g = [g; gF];
    if ~isFront && isfield(fs, 'roof'), if ~isfinite(gR), gR = -1; end, d.diffuserRoofClear = -gR; g = [g; gR]; end
end
g(isnan(g) | g == inf) = 1e3; g(g == -inf) = -1e3;   % 17 Nov: never NaN / inf (lexOptimize SQP); -inf rows (off limits) stay satisfied
% 17 Nov 2026 (R03A crashed 3x: "Objective function is undefined at initial point"): when a pose fails to assemble the
% metrics come back NaN, and lexOptimize's jittered subspace SQP starts cannot begin from NaN. Such a design is already
% infeasible (row 1 counts invalid poses); its metrics become 1e3 so the SQP sees a large, finite error and moves away.
fd = fieldnames(d);
for kf = 1:numel(fd), v = d.(fd{kf}); if isnumeric(v) && any(~isfinite(v(:))), v(~isfinite(v)) = 1e3; d.(fd{kf}) = v; end, end
tl = getfield_or(rp, 'toeLinkCap', []);
if isstruct(tl)                                       % Euler buckling (compression) / yield of the link at its own length, / SF
    Ll = norm(c.tie.outer - c.tie.inner);
    Fall = min(pi^2 * tl.E * tl.I / (tl.K * Ll)^2, tl.A * tl.Sy) / tl.SF;
    d.toeLinkCapRatio = Fall / tl.FyMax;
    g = [g; d.toeLinkRatio - d.toeLinkCapRatio];
end
end

function r = toeLinkRatio(c)
% Upright statics at the design pose under a unit lateral force at the
% contact patch: upper legs and the tie rod / toe link are two-force members,
% the lower ball joint carries a 3-D force (the pushrod on the lower arm
% reacts the out-of-plane part, as structure/cornerMemberForces.m). Six
% equations (force + moment about the lower ball joint), six unknowns.
u = @(v) v / norm(v);
e1 = u(c.upper.mf - c.upper.bj); e2 = u(c.upper.mr - c.upper.bj); e3 = u(c.tie.inner - c.tie.outer);
P = [c.wheel.center(1) c.wheel.center(2) 0]; F = [0 1 0];
rU = c.upper.bj - c.lower.bj; rT = c.tie.outer - c.lower.bj; rP = P - c.lower.bj;
A = [e1(:) e2(:) e3(:) eye(3); cross(rU, e1)' cross(rU, e2)' cross(rT, e3)' zeros(3)];
b = -[F(:); cross(rP, F)'];
if rcond(A) < 1e-12, r = inf; return; end
x = A \ b; r = abs(x(3));
end

function a = apexAngle(arm)
u = arm.mf - arm.bj;
v = arm.mr - arm.bj;
a = atan2d(norm(cross(u, v)), dot(u, v));
end

function a = inclination(arm)
v = arm.mr - arm.mf;
a = atan2d(v(3), v(1));
end

function [r, a] = radialAxial(p, cc, s)
v = p - cc;
a = v * s.';
r = norm(v - a * s);
end

function cl = groundClearance(c, pose)
cp = pose.WC(:,3) - c.wheel.radius;
pts = [pose.UBJ(:,3), pose.LBJ(:,3), pose.TRO(:,3), pose.TRI(:,3), ...
       repmat([c.upper.mf(3), c.upper.mr(3), c.lower.mf(3), c.lower.mr(3)], numel(cp), 1)];
cl = min(pts - cp, [], 'all');
end

function p = mergePoses(a, b)
f = fieldnames(a);
for k = 1:numel(f)
    p.(f{k}) = [a.(f{k}); b.(f{k})];
end
end

function dmin = segSegDist(p1, q1, p2, q2)
% closest distance between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9)
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2; a = d1 * d1.'; e = d2 * d2.'; f = d2 * r.';
cc = d1 * r.'; b = d1 * d2.'; den = a * e - b * b;
if e < 1e-9, dmin = norm(p1 + min(max(-cc / max(a, eps), 0), 1) * d1 - p2); return, end   % degenerate tube (PB0 = PB)
if den > 1e-12, s = min(max((b * f - cc * e) / den, 0), 1); else, s = 0; end
t = (b * s + f) / e;
if t < 0, t = 0; s = min(max(-cc / a, 0), 1); elseif t > 1, t = 1; s = min(max((b - cc) / a, 0), 1); end
dmin = norm((p1 + s * d1) - (p2 + t * d2));
end

