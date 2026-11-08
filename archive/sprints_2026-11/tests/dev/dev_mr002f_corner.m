% dev_mr002f_corner (5 Nov 2026, MR002F = MR002E finalised for CAD, team: "the optimised suspension that accounts for tabs").
% FROM-SCRATCH re-solve of one corner by the MR001/MR002 procedure (generic seed, ranked points order, fundamentals switch on;
% env MR002F_SEED = car for a local re-solve from MR002E) at the MR002 wheelbase / tracks, with the
% frame rules the CAD needs written in as per-point boxes and couplings:
%  tabs: every inboard pickup in the [17.1 23] mm window from its host tube SURFACE (carMR004: MM-5 head R 11.1 + 6 mm weld
%        toe, ISO 13920 class B), host tubes at the MR002E station lines and the rule-size radius 12.7 (Size A / B / C 25.4 OD)
%  front: FURAI on the Front Hoop in the FS T 3.15.1 USIS band (+-3 build tol), FLRAI on the hoop base band (team MR002
%        82.7..200), both at FH X 416 +-2 (one vertical hoop plane; the FH X is held by FS T 2.8.6 / T 2.8.8 / T 4.1.1)
%  rear: RUFAI (USIS band) and RLFAI (base band) on the Main Hoop at 8.0 deg lean (team), base X 1238.9 +-2; RURAI / RLRAI on
%        the rear post X 1720 +-2 (MH brace + diff on the post)
%  actuation: front rocker / damper inside the bulkhead bay AND ahead of the FS T 4.2.1 internal-cross-section sweep (starts
%        100 mm behind the Percy toe; MR002E's damper sat over the legs), clear of the pedal box and the rack by 15 mm; rear
%        rocker / damper clear of the engine envelope (ENGBOX) by 15 mm (MR002E rev C open item 1: RRP2 1.6 mm from the mesh);
%        rocker levers <= 100 mm (carMR003)
% env MR002F_AXLE = front | rear, MR002F_NSTARTS (default 6). Writes reports/MR002F/solve_<axle>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR002F'); if ~isfolder(out), mkdir(out); end
axle = getenv('MR002F_AXLE'); if isempty(axle), axle = 'front'; end
ns = str2double(getenv('MR002F_NSTARTS')); if isnan(ns), ns = 10; end
seed = getenv('MR002F_SEED'); if isempty(seed), seed = 'generic'; end
rs = str2double(getenv('MR002F_RNG')); if isnan(rs), rs = 11; end   % independent chains for wall-time (5 Nov)   % 5 Nov: FROM SCRATCH (team), the MR001/MR002 generic seed
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
[car, lg] = applyFundamentals(mr005fAero(carMR002Eref()));
B = frameBaseMR002E(); S = frameStations(B, struct()); r = S.tubeR; tab = [17.1 23];
usis = [S.sisLoZ + 2 * r + 240, S.sisLoZ + 320] + [3 -3];          % FS T 3.15.1 centreline band, +-3 build tolerance
base = [82.7 200]; ty = @(yTube) yTube + r + tab;                 % pickup Y band for a tube centreline at yTube
% MH base +3.5 mm: FS T 5.7.2/3 head-restraint room at the 8.0 deg lean (dev_mr002f_build rule pass)
lean = 8; mhX0 = 1238.9 + 3.5; mhX = @(z) mhX0 + (z - 82.7) * tand(lean); postX = 1720; tol = 2;
% env MR002F_LOWBASE = 1 (5 Nov 2026, team): the lower inboard pickups on the hoops (FLRAI on the Front Hoop, RLFAI on
% the Main Hoop) sit AT the hoop base node, not anywhere in the 82.7..200 band - a pickup mid-leg bends the hoop (FLRAI at
% Z 200: ~160-340 N m in the FH leg under the 4.7 kN braking leg load) and needs the Z 200 lateral + A-frame. +-tol build
if strcmp(getenv('MR002F_LOWBASE'), '1'), base = 82.7 + [-tol tol]; end
% env MR002F_PLANAR = 1 (5 Nov 2026): rocker pushrod / damper attachments inside the pivot-bearing span (evaluateActuationR)
planar = strcmp(getenv('MR002F_PLANAR'), '1');
if strcmp(axle, 'front')
    fhX = 416; fhY = 191.5; rail = 190.5;                          % MR002E FH_Y, front-bay rail line at the FLFAI / FUFAI posts
    yh = ty(fhY); yr = ty(rail); cb = struct();
    cb.upper_mr = [fhX - tol, yh(1), usis(1); fhX + tol, yh(2), usis(2)];
    cb.lower_mr = [fhX - tol, yh(1), base(1); fhX + tol, yh(2), base(2)];
    cb.upper_mf = [-400, yr(1), 75; 400, yr(2), 420];
    cb.lower_mf = [-400, yr(1), 75; 400, yr(2), 420];
    % RACK (5 Nov, team): above the master cylinders OR above the pedals, against the team pedal box as its L-shape
    % (supplier top view: 240 w x 330 d x 230 h, MCs 110 deep / 112 high ahead of the pedal arms; +20 mm envelope for
    % adjustment / travel, mr005FrameBase().pedalBox) - a cuboid over-reserved the MC zone. Rack clearance: team 15 mm +
    % Narrco collar R 11.25. Upper limit: 15 mm under the upper FBHS (BH_Z1 493.3 -> FUP_Z 412). env MR002F_RACK = mc | pedal
    pb0 = mr005FrameBase().pedalBox; t0 = S.driver.toe(1); o0 = pb0.oversize; fz = S.driver.foot(2); rk = 15 + 11.25;
    xMC = [t0 - pb0.depth - o0, t0 - pb0.depth + pb0.mcDepth + o0]; zMC = fz + pb0.mcHeight + o0; zPed = fz + pb0.height + o0;
    zFB = @(x) 493.3 + (412 - 493.3) * (x - (-444.6)) / (416 + 444.6) - r - rk;   % under the upper FBHS line
    switch lower(getenv('MR002F_RACK'))
        case 'mc',    cb.tie_inner = [-444.6 + r + rk, 125, zMC + rk; xMC(2) - rk, 230, zFB(xMC(2))];
        case 'pedal'   % X limited to where the rack has >= 10 mm of height room under the upper FBHS
            xr = fzero(@(x) zFB(x) - (zPed + rk + 10), [-444.6 416]); cb.tie_inner = [xMC(2) - rk, 125, zPed + rk; min(xr, t0 + o0), 230, zFB(xMC(2) - rk)];
    end
    if isfield(cb, 'tie_inner'), fprintf('rack box (%s): %s\n', getenv('MR002F_RACK'), mat2str(round(cb.tie_inner, 1))); end
    car.chassis.cornerBoxFront_mm = cb;
    car.chassis.hoopCouplingFront = struct('tol', tol, 'lean', 0);
    pb = mr005FrameBase().pedalBox; t = S.driver.toe; o = pb.oversize;
    pedal = [t(1) - pb.depth - o, t(1) + o; -(pb.width / 2 + o), pb.width / 2 + o; S.driver.foot(2), S.driver.foot(2) + pb.height + o];
    xT12 = S.driver.toe(1) + 100 - 24.6 - 15;                      % FS T 4.2.1 sweep start - TTX25 body R 24.6 - 15 mm
    % FS T 3.20.1: pedals and master cylinders >= 25 mm behind all front-bulkhead structure. The team 3-pedal box at the
    % Percy toe reaches X -407, so MR002E's bulkhead (X -300) moves forward (station only: the front-leg posts follow)
    bhx = min(S.bh.x, pedal(1, 1) - 25 - r);
    car.chassis.actuationBoxFront_mm = [bhx + r + 15, min(fhX - r - 15, xT12); 30 180; 75 420];
    car.chassis.actuationKeepOutFront = struct('rockerLeverMax', 100, 'keepOutClearance', 15, 'rackR', 11.25, 'keepOutBoxes', {{pedal}}, 'rockerPlanar', planar);
    fprintf('pedal box env %s; bulkhead X %.1f -> %.1f (FS T 3.20.1: pedals >= 25 mm behind)\n', mat2str(round(pedal)), S.bh.x, bhx);
else
    % 5 Nov: MH half-width from the FS 2027 stations (frameStations: FS T 4.1.1 cockpit-opening template + engine-bay
    % clearance) - MR002E's CAD 255 fails FS T 4.1.1 by 41 mm; the rear post stays at 255
    Bl = frameBaseMR002E(); Bl.mh.lean = lean; Sl = frameStations(Bl, struct()); mhY = Sl.mh.y; poY = Sl.post.y;
    ym = ty(mhY); yp = ty(poY); cb = struct();
    cb.upper_mf = [mhX(usis(1)) - tol, ym(1), usis(1); mhX(usis(2)) + tol, ym(2), usis(2)];
    cb.lower_mf = [mhX(base(1)) - tol, ym(1), base(1); mhX(base(2)) + tol, ym(2), base(2)];
    cb.upper_mr = [postX - tol, yp(1), 75; postX + tol, yp(2), 420];
    cb.lower_mr = [postX - tol, yp(1), 75; postX + tol, yp(2), 420];
    % 5 Nov 2026 (frameTabCheck): the rear toe-link inner had NO box, so the solver left RTLI 8 mm from the toe-link post
    % axis (inside the tube). The post stands on the lower rail at X = RTLI_X (frameMacroModel / rev F) and the rail runs
    % MH base (mhY) -> post base (poY), so the tab window is a band either side of railY(X). Inside an X window of
    % +-TLX mm about the seed the band that is in the window at BOTH ends is a box: outboard (default) or inboard
    % (env MR002F_TLSIDE = in; inboard runs at the ENGBOX side, ~2 mm rod-end clearance)
    % (rev 2, 5 Nov: the +-TLX X window replaced by the exact coupling in evaluateCornerR, rp.toeLinkPost - the post
    % follows RTLI along the whole rail.) Box: anywhere along the rail one tube diameter clear of its end nodes, Z from
    % the lower rail to the lowest upper-rail node (USIS band floor), Y loose; the coupling sets the real Y band.
    sgn = 1 - 2 * strcmp(getenv('MR002F_TLSIDE'), 'in');
    cb.tie_inner = [mhX0 + 2 * r, min(mhY, poY) - r - tab(2) - 5, base(1) - tol; postX - 2 * r, max(mhY, poY) + r + tab(2) + 5, usis(1)];
    car.chassis.toeLinkPostRear = struct('x0', mhX0, 'y0', mhY, 'x1', postX, 'y1', poY, 'r', r, 'tab', tab, 'side', sgn);
    sd = {'outboard', 'inboard'}; fprintf('rear toe-link inner: %s of the post (coupled to the rail), box %s\n', sd{1 + (sgn < 0)}, mat2str(round(cb.tie_inner, 1)));
    car.chassis.cornerBoxRear_mm = cb;
    car.chassis.hoopCouplingRear = struct('tol', tol, 'lean', lean);
    eng = [1141 1629; -230 230; 81 640];                           % MR002E ENGBOX (team CBR600RR envelope)
    % 5 Nov 2026 (r63_lb review): the diff + rear sprocket keep-out of carMR004 (S.chain.odR, the sprocket OD, about the diff
    % axis over the diff width) was missing here - the r63 rocker stage put the damper chassis eye inside the diff
    odR = getfield_or(S.chain, 'odR', 272);
    diffBox = [S.diff.x + [-1 1] * odR / 2; S.diff.y + [-1 1] * S.diff.half; S.diff.z + [-1 1] * odR / 2];
    car.chassis.actuationKeepOutRear = struct('rockerLeverMax', 100, 'keepOutClearance', 15, 'keepOutBoxes', {{eng, diffBox}}, 'rockerPlanar', planar);
end
% env MR002F_HOSTS (6 Nov 2026) = a reports/MR002F csv of the team wireframe tubes [ax ay az bx by bz r]: the actuation clears
% them and puts the rocker pivot / damper eye on one of them, 17.1-23 mm off its surface (evaluateActuationR hostTab)
hf = getenv('MR002F_HOSTS'); if ~isempty(hf), HT = readmatrix(fullfile(out, hf)); for akn = {'actuationKeepOutFront', 'actuationKeepOutRear'}, car.chassis.(akn{1}).frameTubes = HT; car.chassis.(akn{1}).hostTab = [17.1 23]; end, fprintf('host tubes: %d from %s\n', size(HT, 1), hf); end
fprintf('MR002F %s local re-solve, nStarts %d, %s\nfundamentals removed: %s\nUSIS band %s, base band %s, tab %s\n', axle, ns, datestr(now), strjoin(lg, '; '), mat2str(usis, 4), mat2str(base), mat2str(tab));
% env MR002F_ACK = 1 (5 Nov, team: "the Ackermann cannot be so far out of band"): the front Ackermann band [50 100] %
% (opt/kinematicTargets) is ranked right after roll camber, RC height and bump steer and HELD (bandsFirst machinery);
% the unpriced steering bands follow. Roll camber stays first (priced ~19 pts by the ranking study).
if strcmp(getenv('MR002F_ACK'), '1') && strcmp(axle, 'front')
    car.design.bandsFirst = {'front'}; car.design.bandsOrder = {'rollCamber', 'rcHeight', 'bumpSteer', 'ackermann', 'rcMigration', 'anti', 'kpi', 'scrub', 'caster', 'trail'};
    fprintf('Ackermann held after roll camber / RC / bump steer\n');
end
% env MR002F_ACK = 2 (5 Nov, r21/r22 diagnosis): with bump steer held at ~0.001 inside the default 0.02 deg RMS
% tolerance, the rack-above-MC fronts reached only 11.6 / 11.9 % Ackermann (band 50-100). The planar steering
% check (scratch ack/sweep.py) reaches 94-100 % from that rack X, which points at the bump-steer hold rather than the box.
% Ackermann ranks ahead of bump steer, and bump steer is held at 0.1 deg RMS over +-25 mm (rankedTargets MR004 note:
% "~0.1 deg RMS is still a well-sorted FSAE front").
if strcmp(getenv('MR002F_ACK'), '2') && strcmp(axle, 'front')
    car.design.bandsFirst = {'front'}; car.design.bandsOrder = {'rollCamber', 'rcHeight', 'ackermann', 'bumpSteer', 'rcMigration', 'anti', 'kpi', 'scrub', 'caster', 'trail'};
    car.design.bumpSteerTolFront = 0.1;
    fprintf('Ackermann held after roll camber / RC, ahead of bump steer (tol 0.1 deg RMS)\n');
end
% env MR002F_ACK = 3 (5 Nov, r26 + mr002f_ackprobe): ranking Ackermann ahead of bump steer still capped it at 27 %. The
% binding constraint is the inner-wheel TYRE CLEARANCE at lock (evaluateCornerR row 26, 5 mm) against the REAR wishbone
% legs, which run to FURAI / FLRAI on the Front Hoop 414 mm behind the axle: with the hairpin outer lock held at 21.8 deg
% (D.11.1.1.d), 100 % Ackermann needs ~30.6 deg on the inner wheel (r21 reaches 22.5 with 5.0 mm left; the tie rod alone
% at 179 % puts the tyre 45 mm into both rear legs). Only the ARMS can make that room, so the Ackermann band goes FIRST
% (held) and roll camber is minimised in the geometry that clears the inner tyre at lock (team: the band is a requirement).
if strcmp(getenv('MR002F_ACK'), '3') && strcmp(axle, 'front')
    car.design.bandsFirst = {'front'}; car.design.bandsOrder = {'ackermann', 'rollCamber', 'rcHeight', 'bumpSteer', 'rcMigration', 'anti', 'kpi', 'scrub', 'caster', 'trail'};
    fprintf('Ackermann band FIRST (held), then roll camber / RC / bump steer\n');
end
% env MR002F_BSTOL (deg RMS over +-25 mm): explicit front bump-steer hold tolerance. Default = rankedTargets' 0.02
% (team, 5 Nov: "don't compromise on any solves" - the ACK=3 chains no longer relax it to 0.1)
bt = str2double(getenv('MR002F_BSTOL'));
if isfinite(bt) && strcmp(axle, 'front'), car.design.bumpSteerTolFront = bt; fprintf('bump-steer tolerance %g deg RMS\n', bt); end
% env MR002F_BEND = mm (5 Nov, team: "why can't we adopt an eccentric or not straight rear arm?"): the two front REAR
% wishbone legs are cranked this far away from the tyre at the inner-wheel lock zone (rankedParams rearLegBend). Probe on
% r21's frozen arms (tie rod only): 10 mm -> 42 %, 20 mm -> 71 %, 30 mm -> 104 % Ackermann, roll camber / RC untouched.
bd = str2double(getenv('MR002F_BEND')); if ~isfinite(bd), bd = 0; end
if bd > 0 && strcmp(axle, 'front'), car.chassis.rearLegBendFront_mm = bd; fprintf('cranked rear legs: %g mm\n', bd); end
% env MR002F_SEEDFILE = a reports/MR002F solve .mat: local re-solve from that corner (seed 'car')
sf = getenv('MR002F_SEEDFILE');
if ~isempty(sf)
    Sf = load(fullfile(out, sf)); seed = 'car';
    if strcmp(axle, 'front'), car.geometry.hpFront = Sf.hp; else, car.geometry.hpRear = Sf.hp; end
    fprintf('seed corner: %s\n', sf);
end
% env MR002F_KW = ref (5 Nov): design the rockers for MR002E's wheel rates (its QSS-validated setup) instead of the
% 3.0 / 3.2 Hz default - at the default the front motion ratio fell to 0.615 and needed a 550 lb/in spring
if strcmp(getenv('MR002F_KW'), 'ref')
    c0d = applyFundamentals(mr005fAero(carMR002Eref())); if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
    car.design.wheelRateTarget_Npmm = [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm];
    fprintf('wheel-rate target (MR002E) %s N/mm\n', mat2str(round(car.design.wheelRateTarget_Npmm, 2)));
end
T = rankedTargets(car, ''); rp = rankedParams(car, axle);
% env MR002F_ACKLO (5 Nov, team: "at least 30 % Ackermann"; Veneri & Massaro, VSD 2020: FSAE baseline ~32 %, the
% parallel-to-100 % spread moves lap time 0.1-0.4 %): the Ackermann band becomes [ACKLO 100]; the solver tolerance (5)
% then accepts >= ACKLO - 5, so ACKLO 35 holds >= 30 %
alo = str2double(getenv('MR002F_ACKLO'));
if isfinite(alo) && strcmp(axle, 'front')
    ia = find(strcmp({T.front.corner.metric}, 'ackermann')); T.front.corner(ia).target = [alo 100];
    fprintf('Ackermann band [%g 100] (tol %g)\n', alo, T.front.corner(ia).tol);
end
if strcmp(axle, 'front'), hp0 = car.geometry.hpFront; else, hp0 = car.geometry.hpRear; end
c0 = hpToCorner(hp0, rp, axle); [d0, g0] = evaluateCornerR(c0, rp); fprintf('MR002E corner under the new constraints: gMax %.3g\n', max(g0));
if strcmp(getenv('MR002F_DRY'), '1')
    i = find(g0 > 1e-6); fprintf('DRY: violated g rows %s (%s)\n', mat2str(i'), mat2str(g0(i)', 3)); return
end
% env MR002F_TIEACK = Ackermann floor (%) (5 Nov 2026): the designer step of the MR002F front, made reproducible - wishbones
% frozen at the SEEDFILE corner, tie rod (outer + rack end) placed by mr002f_tiedesign for the least bump steer at
% Ackermann >= TIEACK with every evaluateCornerR constraint (rearLegBend from MR002F_BEND). Bounds: steering arm
% [-110 465 150] .. [150 560 420] (tests/dev/mr002f_ackprobe2) and the rack box. Writes solve_front_design_r<rng><tag>.mat
ta = str2double(getenv('MR002F_TIEACK'));
if isfinite(ta) && strcmp(axle, 'front')
    lbT = [-110 465 150, cb.tie_inner(1, :)]; ubT = [150 560 420, cb.tie_inner(2, :)];
    [c1, d1, g1] = mr002f_tiedesign(c0, rp, ta, lbT, ubT);
    hp = cornerToHp(c1, hp0); RR = struct('feasible', all(g1 <= 1e-6), 'gMax', max(g1), 'time_s', 0); da1 = struct();
    note = sprintf('tie rod by mr002f_tiedesign: Ackermann >= %g %%, crank %g mm, seed %s', ta, bd, sf);
    fprintf('TIE DESIGN: Ackermann %.1f %%, bump steer %.4f deg RMS, feasible %d (gMax %.3g)\n', d1.ackermann, d1.bumpSteer, RR.feasible, RR.gMax);
    save(fullfile(out, sprintf('solve_front_design_r%d%s.mat', rs, getenv('MR002F_TAG'))), 'hp', 'RR', 'd0', 'd1', 'g1', 'da1', 'axle', 'ns', 'lg', 'usis', 'base', 'tab', 'bd', 'note');
    return
end
t0 = tic;
stg = getenv('MR002F_STAGES'); if isempty(stg), stg = 'both'; end   % 'actuation' = rockers only, on the SEEDFILE corner
[hp, RR] = optimizeCornerRanked(car, axle, struct('seed', seed, 'nStarts', ns, 'stages', stg, 'rng', rs, 'progress', prog, 'targets', T));
c1 = hpToCorner(hp, rp, axle); [d1, g1] = evaluateCornerR(c1, rp);
fprintf('%s done in %.0f s: feasible %d gMax %.3g\n', upper(axle), toc(t0), RR.feasible, RR.gMax);
fn = fieldnames(d1);
for k = 1:numel(fn), if isnumeric(d1.(fn{k})) && isscalar(d1.(fn{k})), fprintf('%-18s MR002E %10.4f  MR002F %10.4f\n', fn{k}, d0.(fn{k}), d1.(fn{k})); end, end
da1 = struct(); if isfield(c1, 'rocker'), da1 = evaluateActuationR(c1, rp); fprintf('actuation: MR %.3f prog %.3f\n', da1.motionRatio, da1.progression); end
save(fullfile(out, sprintf('solve_%s_%s_r%d%s.mat', axle, seed, rs, getenv('MR002F_TAG'))), 'hp', 'RR', 'd0', 'd1', 'g1', 'da1', 'axle', 'ns', 'lg', 'usis', 'base', 'tab', 'bd');
fprintf('MR002F CORNER DONE %s %s\n', axle, datestr(now));

