cd('C:\Users\yoges\Documents\FSAE_SimSuite'); setup;
UPRIGHT_R = 70; setenv('MRSOLVE_PULL', '0');   % hps already carry attachedTo; pullVariant must not re-seed them
% solve R03A: the rear corner (R02A's formulation + host nodes + toe link on PB + half-shaft window)
% 17 Nov 2026 (Dubai ~09:45): MR003 corner solves on the L04B freeze stations (20261116T223158_9ca398), new constraint set
% (handoff r1.2 section 3.3). Shadow code runs/_dev/hosts (+ runs/_dev/tube125 base):
%  - host nodes that FOLLOW the pickups (hostNodeModel / mr003HostModel: frame r3 node rules, tubes with [now, upsized]
%    radii) and the SSOT section 6 node rule (hostWindowG): front rocker ears on the FUFAI node PU, front damper eyes on
%    BX (one bracket, bodies clear of each other), rear rocker on the RURAI node PM, rear toe link on the RLRAI node PB
%    (evaluateCornerR, with the link clear of every tube), shared-node clevis spacing >= 28 mm (2 x 1.5 D + 2 x 2);
%    with hosts the motion-ratio band 0.9-1.3 and the rod-end misalignment (14 deg, Aurora MM-5T) rows apply;
%  - rear half-shaft window through the cage side bay (CV boot r 45 over 80 mm from the CV centre, shaft r 15, tubes
%    at their upsized radius, 15 + 2 clear; CVs at the DVT-DIFF-A-1 flanges + 25 mm, every pose);
%  - tie rod <= 9.5 deg (T15 limit 10 minus the +-2 mm rack-clamp build tolerance over the 406 mm tie rod, ~0.3 deg,
%    rounded up to 0.5);
%  - rear damper eye: the user asked for CT or CU. Neither can host it with the rocker on PM: PM-CU is 281 mm against a
%    TTX25 of 200 extended (180 at ride) + a 100 mm lever cap, the inboard route crosses the engine (cloud |Y| 223-230 to
%    X 1520), the outboard route is outside the rear actuation box (Y <= 233), and CT is 570 mm away. The candidate set
%    is every existing node that can reach it except PT (user: not PT): CU, CT, PH, PB0, PB; the solver picks.
% Seeds (runs/_dev/hosts/seeds_F03A_R03A.mat, feasSeed = min of the worst corner row, SQP): front = F02D moved <= 1.8 mm
% (tie rod 9.5, lock 21.77); rear = R02A with the new rows met (toe inner on PB, bay opened for the half shaft).
root = 'C:\Users\yoges\Documents\FSAE_SimSuite';
addpath(fullfile(root, 'runs', '_dev', 'tube125'), '-begin');
addpath(fullfile(root, 'runs', '_dev', 'hosts'), '-begin');
% --- 17 Nov 2026 (Dubai ~12:30), user corrections to the rear box logic (diagrams in chat): shadow runs/_dev/hosts2 ---
%  R2: RUFAI / RLFAI need not share a vertical plane (own cage nodes; the rear-post pair R1 stays)
%  R8: the engine / diff BOXES become shapes (mr003KeepOuts: diff CAD cloud, sprocket disc, chain belt, engine STEP cloud) +
%      the swept half shafts / boots + the aero RW hard box (aero r1: X 1461-1848, Z 730-871, |Y| <= 725), part radii
%      rocker 20 / damper 25 / pushrod 8 (cornerEnvelopes), 15 + 2 clear, droop / ride / bump
%  R7: rear actuation box from the node rule: host-node hull over the pickup boxes +- (lever cap 100 + rHi 15.875 + tab 23),
%      X >= MH + r + 17 (behind the main hoop), Z >= the ground-clearance screen; rear dampers clear their mirror
%  CV centres: no part number - DVT-DIFF-A-1 flanges + 25 mm stays (flagged)
addpath(fullfile(root, 'runs', '_dev', 'hosts2'), '-begin');
% --- 17 Nov 2026 (~13:20): user picked rule B for the rocker clevis (bracket foot within 1 OD of the node, ears free);
% runs/_dev/hosts3 adds it + the degenerate-tube / NaN guards that crashed the first two R03A launches
addpath(fullfile(root, 'runs', '_dev', 'hosts3'), '-begin');
addpath(fullfile(root, 'runs', '_dev', 'hosts4'), '-begin');   % NaN metrics -> 1e3 (the launch crash)
addpath(fullfile(root, 'runs', '_dev', 'hosts5'), '-begin');
addpath(fullfile(root, 'runs', '_dev', 'hosts6'), '-begin');   % rocker half-span kept in hp + actuation-only option   % F04 / R04 constraint set (17 Nov 2026, user review)
addpath(fullfile(root, 'runs', '_dev', 'hosts7'), '-begin'); addpath(fullfile(root, 'runs', '_dev', 'hosts8'), '-begin');   % radii keep-outs, pedal profile, BX bracket
addpath(fullfile(root, 'runs', '_dev', 'hosts9'), '-begin');   % rear toe-arm row (R05A)
LAYOUT_RUN = getenv('MRSOLVE_S7_LAYOUT'); if isempty(LAYOUT_RUN), LAYOUT_RUN = '20261116T223158_9ca398'; end   % L04B
J = jsondecode(fileread(fullfile(root, 'runs', LAYOUT_RUN, 'run.json'))); st = J.stages; if iscell(st), st = [st{:}]; end
k = find(strcmp({st.name}, 'layoutMass'), 1); Lq = load(fullfile(root, st(k).outputsPath)); S = Lq.out.S;
[hmF, hmR, hsw] = mr003HostModel(S);
% F04C/D (17 Nov): F04A/F04B front actuation infeasible with the damper eye on BX alone (host window +38 mm, rocker non-planar 136 mm).
% Same treatment as the rear (R03A): every existing front node that can reach is a candidate, the solver picks; the front
% actuation box follows the node rule (host hull +- lever cap 100 + rHi 15.875 + tab 23) instead of the old Y 30-180 / Z 75-420.
hmF.hosts.damper = {'BX', 'BT', 'BB', 'F8', 'FB', 'F7', 'PX', 'BF'};
hmR.hosts.damper = {'CU', 'CT', 'PH', 'PB0', 'PB'};   % CU / CT alone cannot host a 200 mm TTX25 with the rocker on PM (header)
tb = [S.post.x - 2 - 25.4 - 2, S.post.y - 2, 75 - 27.4; S.post.x + 2 + 14, S.post.y + 15.875 + 23, 420 + 27.4];   % PB node region
cc = struct('rack', 'between', 'rackY', [143.78 145.78], 'lowBase', [false true], 'baseBand', [80 230], ...
    'actuationExtra', struct('front', struct('hostModel', hmF), 'rear', struct('hostModel', hmR, 'halfShaftWindow', hsw)), ...
    'tieInnerBoxRear', tb, 'toeLinkPostOff', true);
hmR.mirrorDamper = true;
w = 100 + 15.875 + 23;                                               % lever cap + upsized radius + tab hi
cfx = [S.mh.x + 2 * S.tubeR, S.post.x - 120]; pbx = S.post.x + 2;   % cage front-plane box X, post box X (cornerConstraints)
zCT = 800; zLo = 75;                                                 % CT ~797.5 (brace rule), lowest host Z: pickup band 75 / PB0 108.6
abox = [max(cfx(1) - w, S.mh.x + S.tubeR + 17), pbx + w; S.post.y - w, S.post.y + w; max(zLo - w, 25), zCT + w];
[Kc, ~] = mr003KeepOuts(S, struct('xMin', abox(1, 1), 'voxel', 4)); infl = 17 + 25 + 20;
for jk = 1:numel(Kc), P = Kc(jk).P; kk = all(P >= abox(:, 1).' - infl & P <= abox(:, 2).' + infl, 2); Kc(jk).P = P(kk, :); end
cc.rearFrontPlane = false; cc.actuationBoxRear = abox; cc.keepOutBoxesRear = {[1461 1848; -725 725; 730 871]};
cc.actuationExtra.rear = struct('hostModel', hmR, 'halfShaftWindow', hsw, 'keepOutClouds', Kc);
% --- F04 / R04 constraint set (user review, 17 Nov 2026 ~14:30) ---
%  ground clearance: FS T 2.2.1 30 static + ISO 13920 B 2 = 32 (static pose; was 25 over every pose, an MR001 screen)
%  floor: no suspension point below the floor underside Z = 35 + 10 X / 1550 (aero r1 section 6, SSOT placeholders); rear
%         lower legs + toe link clear the diffuser outer-channel roof (aero r1: 8 deg from X 1290, 18 deg from 1660, |Y|
%         150-485) + 8 mm sandwich + 15 + 2
%  pivot-axis inclination: no row (user: any inclination that is kinematically sound); leg order >= 28 (clevis spacing,
%  SSOT C4 e/D 1.5 + ISO 13920 B) instead of 50; RURAI / RLRAI independent (post window X -120 .. 0); CV articulation 12
%  (user, 17 Nov: the right shaft cannot make 11 with the DVT flange at -166 and the diff 76 mm behind the axle);
%  rocker planar on (user); rear upright radius floor 70 (SSOT section 4; the R03A job had 60)
hsw.articulationMax = 12;
fsF = struct('zf', [35 10 / 1550], 'panel', 8, 'clear', 17); fsR = fsF; fsR.roof = [1290 8 1660 18 150 485];
cc.actuationExtra.rear = struct('hostModel', hmR, 'halfShaftWindow', hsw, 'keepOutClouds', Kc, 'floorSpace', fsR, 'legOrderMin', 28);
cc.actuationExtra.front = struct('hostModel', hmF, 'floorSpace', fsF, 'legOrderMin', 28);
cc.planar = true; cc.rearPostFree = true; cc.postWindow_mm = [-120 0];
Z = load(fullfile(root, 'runs', '_dev', 'hosts5', 'seeds_F04_R04.mat'), 'hpSeedF', 'hpSeedR');   % front F03A, rear feasSeed on the R04 rows
FRONT_CACHE = 'ebc3ead3230ff69f'; FRONT_PULL = false;   % F04F
Q = load(fullfile(root, 'runs', '_cache', 'corners', [FRONT_CACHE '.mat'])); Z.hpSeedF = Q.out.hp.front;   % chosen front corner
Q = load(fullfile(root, 'runs', '_cache', 'corners', '686cd4484665301e.mat')); Z.hpSeedR = Q.out.hp.rear;   % R04C rear (pushrod, feasible)
if FRONT_PULL, hmF.hosts.pivot = {'PL'}; else, hmF.hosts.pivot = {'PU'}; hmF.hosts.damper = {'BX'}; hmF.tabDamper = [17.1 40]; hmF.tabDamperNodes = {'BX'}; end; hmR.hosts.pivot = {'PM'};
cc.actY = [0, 195 + 15.875 + 23]; cc.actZ = [75, 493 + 100 + 15.875 + 23];   % node rule: BT Z 493 + lever + rHi + tab; mirror-damper row guards Y
cc.actuationExtra.front.hostModel = hmF; cc.actuationExtra.rear.hostModel = hmR;
% R05A: the toe link may sit on the RLRAI node PB or the RLFAI node CL (solver picks); its inner box is the hull of both
hmR.hosts.toe = {'PB', 'CL'}; cc.actuationExtra.rear.hostModel = hmR;
cc.tieInnerBoxRear = [cfx(1) - 30, S.post.y - 2, 75 - 27.4; S.post.x + 2 + 14, S.post.y + 15.875 + 23, 420 + 27.4];
cs = {'geometry.rimInnerRadius_m', 0.159; 'geometry.uprightAxialMin_mm', 65.6; 'geometry.uprightRadiusMin_mm', 60; ...
      'design.wheelRateTarget_Npmm', [35.46 41.90]; 'steering.rackTravel_mm', 67.68; 'steering.rackMmPerTurn', 101.65; ...
      'steering.tieRodAngleMax_deg', 9.5; 'steering.rackModel', 'NARRco Mk II 11.4 T15'; ...
      'geometry.hpFront', Z.hpSeedF; 'geometry.hpRear', Z.hpSeedR};
cs = [cs; {'design.minGroundClearance_mm', 32; 'design.maxPivotInclination_deg', 90}];
cs(strcmp(cs(:, 1), 'geometry.uprightRadiusMin_mm'), 2) = {UPRIGHT_R};
PULL = getenv('MRSOLVE_PULL'); if strcmp(PULL, '1'), [cs, hmF, hmR] = pullVariant(cs, hmF, hmR); cc.actuationExtra.rear.hostModel = hmR; cc.actuationExtra.front.hostModel = hmF; end
% ---- R06A probe (18 Nov 2026): rear ACTUATION only on the R05A corner, new row = rocker pivot load ratio cap (hosts10) ----
addpath(fullfile(root, 'runs', '_dev', 'hosts10'), '-begin');
H10 = fullfile(root, 'runs', '_dev', 'hosts10');
J5 = jsondecode(fileread(fullfile(root, 'runs', '20261117T145619_1b67a2', 'run.json'))); s5 = J5.stages; if iscell(s5), s5 = [s5{:}]; end
k5 = find(strcmp({s5.name}, 'corners'), 1); Q5 = load(fullfile(root, s5(k5).outputsPath)); hpR05A = Q5.out.hp.rear;
cs(strcmp(cs(:, 1), 'geometry.hpRear'), 2) = {hpR05A}; cc.actuationExtra.rear.toeArmMin = 127;
fs = fopen(fullfile(H10, 'R06A_probe.txt'), 'w'); fprintf(fs, 'evaluateActuationR: %s\n', which('evaluateActuationR'));
caps = [inf 3.0 2.8 2.6 2.4 2.2 2.0 1.8 1.6 1.4 1.2]; out = cell(numel(caps), 1);
show = @(d) sprintf('pivot ratio %.2f (ride %.2f), rod %.2f, damper %.2f, MR %.3f, progression %.3f, travel %.1f (droop %.1f, bump %.1f), sweep %.1f, mu %.1f, axial off %.1f', d.pivotLoadRatio, d.pivotLoadRatioRide, d.pushrodLoadRatio, d.damperLoadRatio, d.motionRatio, d.progression, d.usableTravel, d.droop, d.bump, d.rockerSweep, d.transmissionAngleMin_deg, d.rockerAxialOffset);
pts6 = @(c) sprintf('PO %s RP %s RD %s P1 %s P2 %s DC %s', mat2str(round(c.pushrod.outer, 1)), mat2str(round(c.rocker.pushrod, 1)), mat2str(round(c.rocker.damper, 1)), mat2str(round(c.rocker.p1, 1)), mat2str(round(c.rocker.p2, 1)), mat2str(round(c.damper.chassis, 1)));
for kc = 1:numel(caps)
    try
        cc.actuationExtra.rear.pivotLoadRatioMax = caps(kc);
        car0 = Lq.out.optimize.car; for kk = 1:size(cs, 1), car0 = setNested(car0, cs{kk, 1}, cs{kk, 2}); end
        [CC0, ~] = cornerConstraintsWindow(S, Lq.out.optimize.window, car0, cc); fn = fieldnames(CC0); for kk = 1:numel(fn), car0.chassis.(fn{kk}) = CC0.(fn{kk}); end
        rpR = rankedParams(car0, 'rear'); cR = hpToCorner(car0.geometry.hpRear, rpR, 'rear'); t0 = tic;
        [d0, g0] = evaluateActuationR(cR, rpR);
        if kc == 1
            fprintf(fs, 'R05A as solved (no cap; rp has the field: %d): worst row %.4f (%d rows); %s\n   %s\n', isfield(rpR, 'pivotLoadRatioMax'), max(g0), numel(g0), show(d0), pts6(cR));
            [dc0, gc0] = evaluateCornerR(cR, rpR); fprintf(fs, '   corner rows: worst %.4f\n', max(gc0)); out{kc} = struct('cap', inf, 'c', cR, 'd', d0, 'g', g0, 'gm', max(g0));
        else
            [cR2, gm, iS] = feasSeed(cR, rpR, 'rear', 'actuation', 30000); [d2, g2] = evaluateActuationR(cR2, rpR);
            fprintf(fs, 'cap %.1f (rp %.1f): worst row %.3f -> %.5f in %.0f s (exit %d, rows violated %s); %s\n   %s\n', caps(kc), rpR.pivotLoadRatioMax, iS.g0max, gm, toc(t0), iS.exitflag, mat2str(iS.rowsViolated), show(d2), pts6(cR2));
            out{kc} = struct('cap', caps(kc), 'c', cR2, 'd', d2, 'g', g2, 'gm', gm, 'hp', cornerToHp(cR2, car0.geometry.hpRear));
        end
    catch e
        fprintf(fs, 'cap %.1f ERROR %s\n', caps(kc), getReport(e, 'extended', 'hyperlinks', 'off'));
    end
    save(fullfile(H10, 'R06A_probe.mat'), 'out', 'caps', 'hpR05A');
end
fprintf(fs, 'done\n'); fclose(fs);
