function S = frameStations(B, v)
%FRAMESTATIONS MR003 frame-station / packaging model (2 Nov 2026): moves the
% CAD-validated MR002E blocks (chassis/frameBaseMR002E.m) by the layout
% variables and returns every station the CAD needs, in mm.
%
%   S = frameStations(B, v)
%   v.dxD   cockpit shift (+ rearward): the driver template, pedals, steering
%           wheel, front bulkhead, Front Hoop and seat move as one block - the
%           wheel-to-hoop (F.5.7.4/5) and hip-to-pedal (F.5.6.6) relations are
%           kept by construction
%   v.dFH   Front Hoop shift relative to the cockpit block (+ rearward); the
%           rules layer keeps it inside F.5.7.5 (<= 250 mm ahead of the wheel)
%           and behind the wheel rim (hoops are free, 2 Nov 2026 team note)
%   v.dMH   Main Hoop base shift relative to the driver (+ rearward)
%   v.lean  Main Hoop lean, deg rearward (F.5.8.3: < 10)
%   v.dzH   driver (hip) height shift, mm (+ up): the whole Percy posture moves
%           with the seat - hip X moves with dxD (hip-to-pedal 915 mm, F.5.6.6)
%   v.gE    extra engine-to-seat-back gap, mm >= 0 (engine, gearbox and the
%           output sprocket move together; the MR002E gap is the minimum)
%   v.L     wheelbase, mm (V.1.2 >= 1525)
%   v.dd    differential X behind the rear axle line, mm (- = ahead)
%   v.dzE   engine height shift, mm (+ up)          } 16 Nov 2026 (Step 6 part 3): the engine pose. Pitch is a rotation
%   v.thE   engine pitch, deg (+ nose up) about the } about the countershaft (output sprocket centre), so the chain
%           countershaft                            } centre distance is kept; yaw / roll stay zero (chain plane)
%   v.dzd   differential height shift, mm (+ up)
%
% Teaching note - why stations are VARIABLES here: in MR001/MR002 the hoops
% were placed by hand, then the masses were read off the result (38.6 % front,
% 318 mm CG). Weight bias is set by WHERE the blocks sit relative to the two
% axles, so the hoop X positions, the wheelbase and the engine gap are the
% real mass-layout levers; the rule layer says how far each may move.
d = getfield_or(v, 'dxD', 0); dFH = getfield_or(v, 'dFH', 0); dMH = getfield_or(v, 'dMH', 0); lean = getfield_or(v, 'lean', B.mh.lean);
gE = getfield_or(v, 'gE', 0); dz = getfield_or(v, 'dzH', 0); L = getfield_or(v, 'L', B.L0); dd = getfield_or(v, 'dd', B.diff.x - B.L0);
dzE = getfield_or(v, 'dzE', 0); thE = getfield_or(v, 'thE', 0); dzd = getfield_or(v, 'dzd', 0);
S.v = struct('dxD', d, 'dzH', dz, 'dFH', dFH, 'dMH', dMH, 'lean', lean, 'gE', gE, 'L', L, 'dd', dd, 'dzE', dzE, 'thE', thE, 'dzd', dzd);
% engine pose FIRST (16 Nov 2026): the engine-bay derivation below (Main Hoop legs, rear rails, harness-bar height) reads
% the posed engine; before, partGeometry was called before the X shift was set, so the bay followed the UNshifted engine
S.engineShift = d + gE;
pv = [B.engine.spr(1) + d + gE, B.engine.spr(3)];               % countershaft (pitch pivot), after the X shift
S.enginePose = struct('pivot_xz', pv, 'th_deg', thE, 'dz', dzE);
poseXZ = @(xz) [pv(1) + (xz(:, 1) - pv(1)) * cosd(thE) + (xz(:, 2) - pv(2)) * sind(thE), ...
                pv(2) - (xz(:, 1) - pv(1)) * sind(thE) + (xz(:, 2) - pv(2)) * cosd(thE) + dzE];
S.engine = B.engine;
c0 = poseXZ([B.engine.com(1) + d + gE, B.engine.com(3)]); S.engine.com([1 3]) = c0;
[bx_, bz_] = meshgrid(B.engine.box(1, :) + d + gE, B.engine.box(3, :)); bxz = poseXZ([bx_(:), bz_(:)]);
S.engine.box(1, :) = [min(bxz(:, 1)), max(bxz(:, 1))]; S.engine.box(3, :) = [min(bxz(:, 2)), max(bxz(:, 2))];
S.engine.spr(1) = pv(1); S.engine.spr(3) = pv(2) + dzE;
S.L = L; S.tubeR = B.tubeR; S.sisLoZ = B.sisLoZ;
S.ruleset = upper(getfield_or(B, 'ruleset', 'FS2027'));   % MR005: FS 2027 by default (rules/checkFrameRules, cockpitTemplates)
% cockpit block
sh2 = @(p) p + [d dz];
S.driver = structfun(@(p) p, B.driver, 'UniformOutput', false);
for f = {'hip', 'sh', 'head', 'knee', 'foot', 'toe'}, S.driver.(f{1}) = sh2(B.driver.(f{1})); end
S.sw = struct('top', sh2(B.sw.top), 'bot', sh2(B.sw.bot), 'rimR', B.sw.rimR);
S.bh = B.bh; S.bh.x = B.bh.x + d;
% pedal box (4 Nov 2026, team floor-mount 3-pedal box, car/carMR003.m brakes.pedalBox_mm): pads at the Percy toe point,
% box + master cylinders forward of it, base on the heel floor. FSAE F.8.6.3 / FS T 3.20.1: pedals and MCs >= 25 mm
% behind all front-bulkhead structure -> the bulkhead moves forward when the cockpit block alone would not leave room.
pb = getfield_or(B, 'pedalBox', []);
if isstruct(pb)
    t = S.driver.toe; o = pb.oversize;
    S.pedalEnv = [t(1) - pb.depth - o, t(1) + o; -(pb.width / 2 + o), pb.width / 2 + o; S.driver.foot(2), S.driver.foot(2) + pb.height + o];
    % L-shape for the keep-outs (supplier top view: the MCs protrude ~110 mm ahead of the mounting plate, MC housing 112 high;
    % the pedal arms fill the rest of the depth to the pad, 230 high)
    mcD = getfield_or(pb, 'mcDepth', 110); mcH = getfield_or(pb, 'mcHeight', 112);
    S.pedalEnvMC = [S.pedalEnv(1, 1), t(1) - pb.depth + mcD; S.pedalEnv(2, :); S.pedalEnv(3, 1), S.driver.foot(2) + mcH + o];
    S.pedalEnvPedal = [t(1) - pb.depth + mcD - o, S.pedalEnv(1, 2); S.pedalEnv(2, :); S.pedalEnv(3, :)];
    S.bh.x = min(S.bh.x, S.pedalEnv(1, 1) - pb.clearance - B.tubeR);
end
S.fh = B.fh; S.fh.x = B.fh.x + d + dFH;
S.fh.topSurf = [S.fh.x, B.fh.topZ + B.tubeR];
% main hoop (same lean-plane construction as MR002_build_car_D.bas)
S.mh = B.mh; S.mh.x = B.mh.x + d + dMH; S.mh.lean = lean;
S.mhX = @(z) S.mh.x + (z - B.mh.baseZ) * tand(lean);
[S.mh.topSurf, S.mh.braceAt, S.mh.topWs] = mhGeometry(S.mh, B.tubeR);
% engine-bay widths and the harness-bar height follow the engine envelope (team CAD
% box, ENGBOX in MR002E_variables) + the 15 mm clearance + the tube radius, so the
% engine drops out between the Main Hoop legs / rear rails and the harness bar
% clears its top (2 Nov 2026, user: account for engine clearance and access)
eHalf = max(abs(S.engine.box(2, :))); eTop = S.engine.box(3, 2); cl = getfield_or(B, 'clear_mm', 15);
if ~getfield_or(B, 'deriveEngineBay', true), eHalf = -inf; eTop = -inf; end   % reproduce an as-built CAD (tests)
S.mh.y = max(B.mh.y, eHalf + cl + B.tubeR);
S.post = B.post; S.post.y = max(B.post.y, eHalf + cl + B.tubeR);
hz = max(B.harnessZ, eTop + cl + B.tubeR);
EG = []; if getfield_or(B, 'useEngineCAD', true) && getfield_or(B, 'deriveEngineBay', true), EG = partGeometry(S, 'engine'); end
if ~isempty(EG)                                  % real engine surface (team STEP) instead of its bounding box
    rB = getfield_or(B, 'harnessR', B.tubeR); tolB = getfield_or(B, 'harnessTol', 2);   % 16 Nov 2026: exact clearance
    for it = 1:6
        xh = S.mhX(hz); dx = EG(:, 1) - xh; need = cl + tolB + rB;
        near = abs(dx) < need & abs(EG(:, 2)) <= S.mh.y;
        hzNew = B.harnessZ; if any(near), hzNew = max(hzNew, max(EG(near, 3) + sqrt(need ^ 2 - dx(near) .^ 2))); end
        if abs(hzNew - hz) < 0.05, hz = hzNew; break, end
        hz = hzNew;
    end
    S.mh.y = B.mh.y; S.post.y = B.post.y;
    zz = EG(:, 3); xl = S.mhX(zz); nearL = abs(EG(:, 1) - xl) <= B.tubeR + cl;      % points beside the Main Hoop legs
    if any(nearL), S.mh.y = max(S.mh.y, max(abs(EG(nearL, 2))) + cl + B.tubeR); end
    nearP = abs(EG(:, 1) - (L + B.post.dx)) <= B.tubeR + cl;
    if any(nearP), S.post.y = max(S.post.y, max(abs(EG(nearP, 2))) + cl + B.tubeR); end
    S.engineCAD = true;
end
S.mh.zTaper = max(S.mh.zTaper, hz);
[S.mh.topSurf, S.mh.braceAt, S.mh.topWs] = mhGeometry(S.mh, B.tubeR);
S.harness = [S.mhX(hz), hz];
% T.1.1 cockpit-opening template (rules/cockpitTemplates.m): the Main Hoop half-width at the upper SIS must let the 600 mm
% template (550 mm wide 100 mm from its rear) drop between the upper SIS tubes; the rails run straight FH node -> MH node
if strcmp(S.ruleset, 'FSAE2027'), zU0 = max(S.sisLoZ - B.tubeR + 290 - B.tubeR, S.sisLoZ + 2 * B.tubeR + 240);   % FSAE F.6.4.4.b AND FS T 3.15.1
else, zU0 = S.sisLoZ + 2 * B.tubeR + 240; end             % FS T 3.15.1: tube completely >= 240 above the LSIS top
S.usisZ = getfield_or(B, 'usisZ', zU0 + getfield_or(B, 'usisTol', usisTolDefault()));   % + build tolerance (buildTolerance.usis)   % lowest USIS centreline FSAE F.6.4.4.b AND FS T 3.15.1 allow
if getfield_or(B, 'deriveCockpit', true)
    Ct = cockpitTemplates(S, [], struct('t11half', getfield_or(B, 't11half', buildTolerance().t11half))); S.mh.y = max(S.mh.y, Ct.yMreq);   % B.t11half: reproduce older tolerance settings
    [S.mh.topSurf, S.mh.braceAt, S.mh.topWs] = mhGeometry(S.mh, B.tubeR);
end
% engine block
% (posed above: X shift d + gE, pitch thE about the countershaft, height dzE)
% rear: axle, differential, post
S.diff = B.diff; S.diff.x = L + dd; S.diff.z = B.diff.z + dzd;
S.post.x = L + B.post.dx;
S.rearWheelY = B.rearWheelY;
S.frameX = [S.bh.x, S.post.x];
% chain centre distance (output sprocket -> diff sprocket, side view)
S.chain = B.chain;
S.chain.C = hypot(S.diff.x - S.engine.spr(1), S.diff.z - S.engine.spr(3));
pd = @(z) B.chain.pitch / sind(180 / z);
S.chain.pdF = pd(B.chain.zF); S.chain.pdR = pd(B.chain.zR);
od = @(z) B.chain.pitch * (0.6 + cotd(180 / z)); S.chain.odF = od(B.chain.zF); S.chain.odR = od(B.chain.zR);
S.chain.wrap = 180 - 2 * asind(min((S.chain.pdR - S.chain.pdF) / (2 * S.chain.C), 1));   % wrap on the small sprocket
% half shafts in plan view: diff output (Y = half) -> wheel centre (Y = 605)
lat = B.rearWheelY - B.diff.half;
S.halfShaft.planAngle = atand(abs(dd) / lat);
yE = max(abs(B.engine.box(2, :)));                      % shaft X where it passes the engine box side
S.halfShaft.xAtEngineSide = S.diff.x - dd * (yE - B.diff.half) / lat;
S.halfShaft.engineClear = S.halfShaft.xAtEngineSide - S.engine.box(1, 2);
end

function [top, brace, wsTop] = mhGeometry(mh, r)
% Main Hoop top surface and brace attachment in the leaned plane
L = mh.lean; cl = cosd(L);
wst = (mh.zTaper - mh.baseZ) / cl; wsb = (mh.zBend - mh.baseZ) / cl;
ul = hypot(mh.y - mh.yBend, wsb - wst); uy = -(mh.y - mh.yBend) / ul; uz = (wsb - wst) / ul;
cth = -uy; th = acos(cth); sth = sin(th);
ny = -1 - cth * uy; nz = -cth * uz; nl = hypot(ny, nz); nz = nz / nl;
wsTop = wsb + mh.r * (sth * uz + (1 - cth) * nz);
P = @(ws) [mh.x + ws * sind(L), mh.baseZ + ws * cl];
top = P(wsTop + r);
brace = P((mh.braceZ - mh.baseZ) / cl);
end

function t = usisTolDefault()
% ISO 13920 class B tolerance on the USIS height (chassis/buildTolerance.m: 120-400, +-2; was a hard 3 before 16 Nov 2026)
persistent v
if isempty(v), v = buildTolerance().usis; end
t = v;
end
