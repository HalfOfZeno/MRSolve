function [CC, info] = cornerConstraints(S, car, opts)
%CORNERCONSTRAINTS The corner-solve constraint set (Step 7) derived from the frame stations (16 Nov 2026).
% The port of archive/sprints_2026-11/tests/dev/dev_mr002f_corner.m (5-6 Nov 2026, the solves behind the MR002F
% corners r77 / r78), with every value traced to a station of chassis/frameStations instead of the MR002E CAD
% numbers, so the corners follow whatever frame Step 6 releases. Until now these values lived only in that archived
% script (MR002F.solveConstraints lists them as 'unknown'). Returns the car.chassis fields that
% opt/ranked/rankedParams, evaluateCornerR and evaluateActuationR read:
%   front: cornerBoxFront_mm, hoopCouplingFront, actuationBoxFront_mm, actuationKeepOutFront
%   rear:  cornerBoxRear_mm,  hoopCouplingRear,  toeLinkPostRear,      actuationKeepOutRear
%
%   CC = cornerConstraints(S, car)      then  for f = fieldnames(CC)', car.chassis.(f{1}) = CC.(f{1}); end
%   [CC, info] = cornerConstraints(S, car, opts)        (car is read for nothing yet: kept for the rear actuation box)
%     opts.tab         [lo hi] pickup bolt centre from the host tube SURFACE, mm (default [17.1 23]: MM-5 head R 11.1
%                      + 6 mm weld toe .. 23, ISO 13920 class B; carMR004)
%     opts.tol         hoop-plane / node build tolerance, mm (default chassis/buildTolerance .pickup: ISO 13920 class B,
%                      120-400, +-2)
%     opts.usisTol     USIS band build tolerance, mm (default buildTolerance .usis: +-2; the r77 / r78 solves used 3)
%     opts.keepOutClearance  rocker / damper / pushrod clearance to the keep-outs, mm (default 15 team clearance +
%                      buildTolerance .part 2 = 17; the r77 / r78 solves used 15)
%     opts.lowBase     [front rear]: the LOWER inboard pickups on the hoops sit AT the hoop base node (+-tol) instead
%                      of anywhere in opts.baseBand (default [true true]: team, 5 Nov 2026 - a pickup mid-leg bends the
%                      hoop, FLRAI at Z 200 put ~160-340 N m into the FH leg; the r77 front used false)
%     opts.baseBand    [lo hi] hoop-base band when lowBase is false (default [baseZ 200], team MR002)
%     opts.frontLegX   X range of the front-leg pickups (upper / lower mf), default [S.bh.x + 2r, S.fh.x - 2r]: inside
%                      the front bay, one tube diameter clear of the bulkhead and the Front Hoop (r77: [-400 400])
%     opts.legZ        Z range of the front-leg and rear-post pickups (default [75 420], team MR002)
%     opts.rack        'mc' (default, r77) | 'pedal': the steering rack above the master cylinders or above the pedals
%     opts.rackClear   [team clearance, Narrco collar R] (default [15 11.25])
%     opts.rackY       rack-end Y band (default [125 230])
%     opts.frontRailY  front-bay rail line at the FLFAI / FUFAI posts (default 190.5: MR002E CAD; Step 6 keeps the
%                      front-bay widths)
%     opts.fupZ        upper FBHS node Z at the Front Hoop (default 412, MR002E FUP_Z): the rack stays 15 mm + collar
%                      under the upper FBHS line from the bulkhead top (S.bh.x, S.bh.z1) to (S.fh.x, fupZ)
%     opts.actY / actZ front rocker / damper box Y and Z (default [30 180] / [75 420])
%     opts.pedalBox    team floor-mount 3-pedal box (default 240 w x 330 d x 230 h, MCs 110 deep x 112 high, +20 mm
%                      envelope; supplier top view, 5 Nov 2026)
%     opts.mhXShift    mm added to the Main Hoop base X (default 0; the r78 reproduction uses 3.5, the dev script's
%                      FS T 5.7.2/3 head-restraint room at 8.0 deg lean - Step 6 checks those rows itself)
%     opts.toeLinkSide +1 outboard (default) | -1 inboard of the rear toe-link post
%     opts.rearCage    true (default, user 16 Nov 2026: "Do not constrain RU/RL FAI on the main hoop, this will not be
%                      able to fit the engine or have good kinematic performance. It can form its own rear cage with the
%                      diff inside"): RUFAI / RLFAI sit on the FRONT plane of a rear cage - a vertical plane (coupled
%                      +-tol, lean 0) anywhere in opts.cageFrontX, on the cage side rails at the rear-post Y (outside the
%                      posed engine envelope + clearance by frameStations), Z in opts.legZ; the frame follows the
%                      pickups (pickups first). false = the MR002F rule (RLFAI at the MH base node, RUFAI on the MH)
%     opts.cageFrontX  [lo hi] X window of the cage front plane (default [MH base X + 2 r, rear post X - 120])
%     opts.planar      rocker attachments inside the pivot-bearing span (default false)
%     opts.hostTubes   struct .front / .rear: N x 7 [ax ay az bx by bz r] frame tubes the rockers / dampers mount to
%                      and clear (default empty: until the frame member logic is encoded; reports/MR002F/hosts_*_v3.csv
%                      reproduce the MR002E solves)
%   info  .source (one line per field), .needs (data still missing)
if nargin < 2, car = struct(); end %#ok<NASGU>
if nargin < 3 || isempty(opts), opts = struct(); end
BT = buildTolerance();          % 16 Nov 2026 (user): tolerances per the relevant standards (ISO 13920 class B)
r = S.tubeR; tab = getfield_or(opts, 'tab', [17.1 23]); tol = getfield_or(opts, 'tol', BT.pickup);
ut = getfield_or(opts, 'usisTol', BT.usis); lowBase = getfield_or(opts, 'lowBase', [true true]);
koc = getfield_or(opts, 'keepOutClearance', 15 + BT.part);
if isscalar(lowBase), lowBase = [lowBase lowBase]; end
legZ = getfield_or(opts, 'legZ', [75 420]);
usis = [S.sisLoZ + 2 * r + 240, S.sisLoZ + 320] + [ut -ut];      % FS T 3.15.1 USIS centreline band, +- build tolerance
ty = @(yTube) yTube + r + tab;                                     % pickup Y band for a tube centreline at yTube
CC = struct(); src = {}; needs = {};

% ---------------------------------------------------------------------------------------------------------- front
fhX = S.fh.x; fhY = S.fh.y;
baseF = baseBand(S.fh.baseZ, lowBase(1));
yh = ty(fhY); yr = ty(getfield_or(opts, 'frontRailY', 190.5));
fx = getfield_or(opts, 'frontLegX', [S.bh.x + 2 * r, fhX - 2 * r]);
cb = struct();
cb.upper_mr = [fhX - tol, yh(1), usis(1); fhX + tol, yh(2), usis(2)];          % FURAI on the Front Hoop, USIS band
cb.lower_mr = [fhX - tol, yh(1), baseF(1); fhX + tol, yh(2), baseF(2)];        % FLRAI at the hoop base
cb.upper_mf = [fx(1), yr(1), legZ(1); fx(2), yr(2), legZ(2)];                  % FUFAI / FLFAI on the front-bay posts
cb.lower_mf = cb.upper_mf;
% steering rack: above the master cylinders ('mc') or above the pedals ('pedal'), against the team pedal box as its
% L-shape, 15 mm + collar clear, under the upper FBHS line
pb = getfield_or(opts, 'pedalBox', struct('width', 240, 'depth', 330, 'height', 230, 'mcDepth', 110, 'mcHeight', 112, 'oversize', 20));
t0 = S.driver.toe(1); o = pb.oversize; fz = S.driver.foot(2); rk = sum(getfield_or(opts, 'rackClear', [15 11.25]));
pedal = [t0 - pb.depth - o, t0 + o; -(pb.width / 2 + o), pb.width / 2 + o; fz, fz + pb.height + o];
xMC = [t0 - pb.depth - o, t0 - pb.depth + pb.mcDepth + o]; zMC = fz + pb.mcHeight + o; zPed = fz + pb.height + o;
% 17 Nov 2026 (user: "the pedal box is not a cuboid"): the keep-out the actuation rows see is the box's side PROFILE extruded
% across its width: MCs + housing 112 high for the first ~190 mm from the MC tips, then the pedal arms rising to the pads
% (230) at the Percy toe (supplier drawing cad/parts/PedalBox_side_230.png, 0.77 mm/px: housing to u 190, pads at u 330).
% Offset by the 20 mm envelope; the floor side stays at the foot plane. Convex in X-Z, extruded |Y| <= width/2 + o.
hD = getfield_or(pb, 'housingDepth', 190); x0 = t0 - pb.depth; sl = [pb.depth - hD, pb.height - pb.mcHeight]; nn = [-sl(2), sl(1)] / norm(sl);
a1 = [hD, pb.mcHeight] + o * nn; a2 = [pb.depth, pb.height] + o * nn; tt = (pb.mcHeight + o - a1(2)) / (a2(2) - a1(2)); c1 = a1 + tt * (a2 - a1);
uv = [-o 0; -o pb.mcHeight + o; c1; a2; pb.depth + o pb.height + o; pb.depth + o 0];
pedalPrism = struct('type', 'prismXZ', 'poly', [x0 + uv(:, 1), fz + uv(:, 2)], 'y', [-(pb.width / 2 + o), pb.width / 2 + o]);
% the bulkhead: frameStations already pushed it ahead of the pedal box when S carries the pedal envelope (FS T 3.20.1);
% otherwise (the MR002E base) the dev script's push, 25 mm + tube radius ahead of the box
if isfield(S, 'pedalEnv'), bhx = S.bh.x; else, bhx = min(S.bh.x, pedal(1, 1) - 25 - r); end
fupZ = getfield_or(opts, 'fupZ', 412);
zFB = @(x) S.bh.z1 + (fupZ - S.bh.z1) * (x - bhx) / (fhX - bhx) - r - rk;    % under the upper FBHS line
rkY = getfield_or(opts, 'rackY', [125 230]);
switch lower(getfield_or(opts, 'rack', 'mc'))
    case 'mc'
        cb.tie_inner = [bhx + r + rk, rkY(1), zMC + rk; xMC(2) - rk, rkY(2), zFB(xMC(2))];
    case 'pedal'      % X limited to where the rack has >= 10 mm of height room under the upper FBHS
        xr = fzero(@(x) zFB(x) - (zPed + rk + 10), [bhx fhX]);
        cb.tie_inner = [xMC(2) - rk, rkY(1), zPed + rk; min(xr, t0 + o), rkY(2), zFB(xMC(2) - rk)];
    case 'between'    % 17 Nov 2026 (NARRco Mk II 11.4 T15: tie rods <= 10 deg to the rack axis, so the rack sits level
                      % with the steering arm): between the pedal-box rear face (envelope) and the FS T 4.2.1 template end
                      % plane (100 mm behind the pedal face), above the Percy toe, under the upper FBHS line -> front steer
                      % (steering arm ahead of the wheel centre). With the cockpit forward the axle line is at Percy's shins.
        xe = t0 + 100; xr0 = t0 + o + rk; xr1 = max(xr0, xe - rk);
        zlo = S.driver.toe(2) + getfield_or(opts, 'rackFootClear', 10);
        cb.tie_inner = [xr0, rkY(1), zlo; xr1, rkY(2), min(zFB(xr0), zFB(xr1))];
    otherwise
        error('cornerConstraints:rack', 'opts.rack must be ''mc'', ''pedal'' or ''between''.');
end
CC.cornerBoxFront_mm = cb;
CC.hoopCouplingFront = struct('tol', tol, 'lean', 0);
% front rocker / damper: inside the bulkhead bay AND ahead of the FS T 4.2.1 internal-cross-section sweep (starts
% 100 mm behind the Percy toe; minus the TTX25 body R 24.6 and 15 mm), clear of the pedal box and the rack
xT12 = t0 + 100 - 24.6 - 15;
CC.actuationBoxFront_mm = [bhx + r + 15, min(fhX - r - 15, xT12); getfield_or(opts, 'actY', [30 180]); getfield_or(opts, 'actZ', [75 420])];
CC.actuationKeepOutFront = struct('rockerLeverMax', 100, 'keepOutClearance', koc, 'rackR', 11.25, 'keepOutBoxes', {{pedalPrism}}, ...
    'rockerPlanar', getfield_or(opts, 'planar', false));
src(end + 1, :) = {'front', sprintf('FH X %.1f Y %.1f, bulkhead X %.1f (%s), USIS band %s, base %s, rack %s, pedal box %s', ...
    fhX, fhY, bhx, ternary(isfield(S, 'pedalEnv'), 'frameStations', 'pushed 25 + r ahead of the pedal box'), ...
    mat2str(usis, 4), mat2str(baseF, 4), getfield_or(opts, 'rack', 'mc'), mat2str(round(pedal, 1)))};

% ----------------------------------------------------------------------------------------------------------- rear
lean = S.mh.lean; xs = getfield_or(opts, 'mhXShift', 0);
mhX0 = S.mh.x + xs; mhX = @(z) mhX0 + (z - S.mh.baseZ) * tand(lean);
mhY = S.mh.y; poY = S.post.y; postX = S.post.x;
baseR = baseBand(S.mh.baseZ, lowBase(2));
ym = ty(mhY); yp = ty(poY); cb = struct();
sgn = getfield_or(opts, 'toeLinkSide', 1);
cage = getfield_or(opts, 'rearCage', true);
cb.upper_mr = [postX - tol, yp(1), legZ(1); postX + tol, yp(2), legZ(2)];                     % RURAI / RLRAI on the post
cb.lower_mr = cb.upper_mr;
if cage
    % 16 Nov 2026 (user): the rear pickups form their OWN rear cage around the diff; RUFAI / RLFAI on its front plane,
    % anywhere between the Main Hoop and the post, on the cage side rails (rear-post Y, already outside the engine
    % envelope + clearance), Z free in legZ - the cage nodes follow the pickups
    cfx = getfield_or(opts, 'cageFrontX', [mhX0 + 2 * r, postX - 120]);
    cb.upper_mf = [cfx(1), yp(1), legZ(1); cfx(2), yp(2), legZ(2)];
    cb.lower_mf = cb.upper_mf;
    % toe-link inner: along the cage lower rail (cage front -> post), one tube diameter clear of the post node
    cb.tie_inner = [cfx(1), poY - r - tab(2) - 5, baseR(1) - tol; postX - 2 * r, poY + r + tab(2) + 5, usis(1)];
    CC.cornerBoxRear_mm = cb;
    CC.hoopCouplingRear = struct('tol', tol, 'lean', 0);                 % cage front plane: vertical, both pickups on it
    CC.toeLinkPostRear = struct('x0', cfx(1), 'y0', poY, 'x1', postX, 'y1', poY, 'r', r, 'tab', tab, 'side', sgn);
else
    cb.upper_mf = [mhX(usis(1)) - tol, ym(1), usis(1); mhX(usis(2)) + tol, ym(2), usis(2)];       % RUFAI on the Main Hoop
    cb.lower_mf = [mhX(baseR(1)) - tol, ym(1), baseR(1); mhX(baseR(2)) + tol, ym(2), baseR(2)];   % RLFAI at its base
    % rear toe-link inner: anywhere along the lower rail (MH base -> post base) one tube diameter clear of its end nodes,
    % Z from the lower rail to the USIS band floor, Y loose; evaluateCornerR's toe-link post coupling sets the real Y band
    cb.tie_inner = [mhX0 + 2 * r, min(mhY, poY) - r - tab(2) - 5, baseR(1) - tol; postX - 2 * r, max(mhY, poY) + r + tab(2) + 5, usis(1)];
    CC.cornerBoxRear_mm = cb;
    CC.hoopCouplingRear = struct('tol', tol, 'lean', lean);
    CC.toeLinkPostRear = struct('x0', mhX0, 'y0', mhY, 'x1', postX, 'y1', poY, 'r', r, 'tab', tab, 'side', sgn);
end
% keep-outs: the (posed) engine envelope and the diff + rear sprocket (sprocket OD about the diff axis, diff width)
eng = S.engine.box;
odR = getfield_or(S.chain, 'odR', 272);
diffBox = [S.diff.x + [-1 1] * odR / 2; S.diff.y + [-1 1] * S.diff.half; S.diff.z + [-1 1] * odR / 2];
CC.actuationKeepOutRear = struct('rockerLeverMax', 100, 'keepOutClearance', koc, 'keepOutBoxes', {{eng, diffBox}}, ...
    'rockerPlanar', getfield_or(opts, 'planar', false));
src(end + 1, :) = {'rear', sprintf('%s; post X %.1f Y %.1f, base %s, engine box %s, diff box %s', ...
    ternary(cage, sprintf('REAR CAGE (RUFAI / RLFAI off the Main Hoop): front plane X %s on rails Y %.1f', mat2str(round(getfield_or(opts, 'cageFrontX', [mhX0 + 2 * r, postX - 120]), 1)), poY), ...
    sprintf('MH base X %.1f lean %.2f Y %.1f', mhX0, lean, mhY)), postX, poY, mat2str(baseR, 4), mat2str(round(eng, 1)), mat2str(round(diffBox, 1)))};

% 17 Nov 2026 (user, frame chat: "always use existing nodes"): actuation host NODES. opts.actuationNodes.front / .rear =
% struct('pivot', K x 3, 'damperChassis', M x 3, 'window', w, 'dims', 3): the rocker pivot (mid p1-p2) and the damper
% chassis eye within w of a host node (evaluateActuationR nodeWindowG); opts.toeInnerHost.rear = [x y z w]: the rear
% toe-link inner pickup inside a w box round that node (a tab on the node, e.g. PB = the RLRAI node)
an = getfield_or(opts, 'actuationNodes', struct());
for ax = {'front', 'rear'}
    f = ternary(strcmp(ax{1}, 'front'), 'actuationKeepOutFront', 'actuationKeepOutRear');
    if isfield(an, ax{1}) && isstruct(an.(ax{1})), CC.(f).actuationNodes = an.(ax{1}); end
end
th = getfield_or(opts, 'toeInnerHost', struct());
if isfield(th, 'rear') && numel(th.rear) == 4
    q = th.rear(:)'; CC.cornerBoxRear_mm.tie_inner = [q(1:3) - q(4); q(1:3) + q(4)];
    src(end + 1, :) = {'rear', sprintf('toe-link inner on the host node (%.1f, %.1f, %.1f) +- %.0f', q)};
end
% 17 Nov 2026 (MR003 F03A / R03A): opts.actuationExtra.front / .rear = struct whose fields are copied into
% actuationKeepOutFront / Rear (rankedParams copies those into rp for BOTH the corner and the actuation rows): hostModel
% (hostNodeModel, the nodes that follow the pickups) and halfShaftWindow (rear). opts.tieInnerBoxRear = [lo; hi] replaces
% the rear toe-link inner box (the PB node region).
ae = getfield_or(opts, 'actuationExtra', struct());
for ax = {'front', 'rear'}
    f = ternary(strcmp(ax{1}, 'front'), 'actuationKeepOutFront', 'actuationKeepOutRear');
    if isfield(ae, ax{1}) && isstruct(ae.(ax{1})), fx2 = fieldnames(ae.(ax{1})); for kx = 1:numel(fx2), CC.(f).(fx2{kx}) = ae.(ax{1}).(fx2{kx}); end, end
end
if ~getfield_or(opts, 'rearFrontPlane', true), CC.hoopCouplingRear.frontPlane = false; end
if getfield_or(opts, 'rearPostFree', false), CC.hoopCouplingRear.post = false; end   % 17 Nov (user): RURAI / RLRAI need not share X
abr = getfield_or(opts, 'actuationBoxRear', []); if ~isempty(abr), CC.actuationBoxRear_mm = abr; end
% opts.keepOutBoxesRear replaces the rear keep-out boxes (the engine and diff boxes when their clouds come in actuationExtra)
if isfield(opts, 'keepOutBoxesRear'), CC.actuationKeepOutRear.keepOutBoxes = opts.keepOutBoxesRear; end
tbr = getfield_or(opts, 'tieInnerBoxRear', []);
% opts.toeLinkPostOff: the toe-link post row (plan offset from the rail line) is a special case of the host-node
% row (hostWindowG on the RLRAI node, any tab direction round the tube); drop it so a tab under the rail is allowed
if getfield_or(opts, 'toeLinkPostOff', false), CC.toeLinkPostRear = []; end
if ~isempty(tbr), CC.cornerBoxRear_mm.tie_inner = tbr; src(end + 1, :) = {'rear', sprintf('toe-link inner box %s (PB node region)', mat2str(round(tbr, 1)))}; end

ht = getfield_or(opts, 'hostTubes', struct());
for ax = {'front', 'rear'}
    f = ternary(strcmp(ax{1}, 'front'), 'actuationKeepOutFront', 'actuationKeepOutRear');
    if isfield(ht, ax{1}) && ~isempty(ht.(ax{1}))
        CC.(f).frameTubes = ht.(ax{1}); CC.(f).hostTab = tab;
    end
end
if ~isfield(ht, 'front') || isempty(ht.front)
    needs{end + 1} = 'frame member logic (host tubes for the rocker pivots / damper eyes): the actuation stage runs without host-tab rows';
end
needs{end + 1} = 'rear rocker / damper box (chassis.actuationBoxRear_mm): the car''s own value is used (not derived from the stations yet)';
if cage
    needs{end + 1} = 'rear cage member logic (user, other chat, 16 Nov 2026): the cage front-plane laterals must clear the engine; the corner boxes use the rails at the post Y';
end
info = struct('source', {src}, 'needs', {needs}, 'usis', usis, 'baseFront', baseF, 'baseRear', baseR, 'bulkheadX', bhx, 'pedal', pedal, ...
    'rearCage', cage);

    function b = baseBand(z0, low)
        if low, b = z0 + [-tol tol]; else, b = getfield_or(opts, 'baseBand', [z0 200]); end
    end
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end

