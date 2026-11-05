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
    car.chassis.actuationKeepOutFront = struct('rockerLeverMax', 100, 'keepOutClearance', 15, 'rackR', 11.25, 'keepOutBoxes', {{pedal}});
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
    car.chassis.cornerBoxRear_mm = cb;
    car.chassis.hoopCouplingRear = struct('tol', tol, 'lean', lean);
    eng = [1141 1629; -230 230; 81 640];                           % MR002E ENGBOX (team CBR600RR envelope)
    car.chassis.actuationKeepOutRear = struct('rockerLeverMax', 100, 'keepOutClearance', 15, 'keepOutBoxes', {{eng}});
end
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
