function P = poseCar(car, state, M)
%POSECAR Rigid-body transform of every CAD body for a vehicle state.
%
%   P = poseCar(car, state)        (builds cadModel(car) - pass M to avoid that)
%   P = poseCar(M, state)          M = cadModel(car)
%   P = poseCar(car, state, M)
%
%   state (every field optional, default 0 / static ride):
%     roll_deg    sprung-mass roll, + = LEFT side down (transient model sign)
%     pitch_deg   + = nose down
%     heave_mm    sprung-mass heave, + up
%     yaw_deg     heading, + = anticlockwise seen from above (left turn)
%     x_mm, y_mm  world position of the CG (default: the CG's own body-frame
%                 position, so a zero state leaves the car at the hardpoint origin)
%     travel_mm   [FL FR RL RR] wheel travel, + = bump (wheel up relative to the body)
%     steer_deg   road-wheel steer, vehicle frame, + = left turn (front axle)
%     rack_mm     FL rack displacement - overrides steer_deg when given
%
%   P.T.(body)    4 x 4 world transforms (hgtransform 'Matrix'), one per body
%                 of cadModel: chassis, upper_arm_<c>, lower_arm_<c>, upright_<c>,
%                 wheel_<c>, tierod_<c>, pushrod_<c>, bellcrank_<c>, damper_<c>
%   P.Tbody       the sprung-mass transform alone
%   P.corner.(c)  posed points, WORLD frame mm: wheelCenter, contactPatch, UBJ,
%                 LBJ, TRO, TRI, pushrodIn, bellcrankArm, damperArm, IC (instant
%                 centre of the front view), heading / leftDir / up (unit vectors
%                 of the tyre), spinAxis, kingpinDir, camber_deg (chassis, SAE),
%                 camberGround_deg (chassis camber + roll), toe_deg, steer_deg,
%                 thetaL, thetaBc, converged
%   P.axle.(front|rear)  RC (world), rcHeight_mm (above the local ground),
%                 ICL / ICR, the contact patches, converged
%   P.state       the resolved state
%
% HOW A CORNER IS POSED. Each wheel's travel is inverted to the lower-arm
% angle thetaL on that side (cadModel's M.kin), the steer to a rack
% displacement (M.steer; the right rack moves the opposite way, as in
% computeAckermannSweep), and solveCornerPose closes the double wishbone +
% tie rod for (thetaL, rack). From the solved pose the rigid transforms are:
%   lower / upper arm : rotation about the arm's chassis axis (thetaL / thetaU)
%   upright, wheel    : R = Rspin * Rbase, t = UBJ - R * UBJ0 (uprightTransformPoint)
%   tie rod, pushrod  : minimal rotation aligning the reference rod onto the
%                       posed rod, anchored at the inner / arm end
%   bellcrank         : rotation about its pivot axis by thetaBc (solveBellcrank)
%   damper            : rotation about the chassis mount onto the posed rocker
%                       point (a rigid stand-in: the real damper telescopes)
% These are built in the hardpoint frame, mapped to the body frame by the
% reflection F = diag([-1 1 1 1]) (T_body = F T F), and placed in the world
% by the sprung-mass transform
%   Tbody = Trans([x y cg_z + heave]) Rz(yaw) Ry(pitch) Rx(-roll) Trans(-cg)
% so the body rotates about the CG. Because the wheel's chassis-frame
% position already contains its travel, applying Tbody to it puts a wheel
% whose travel equals the body's local drop back on the ground - the same
% kinematics the transient model integrates (transientDerivs: travel = -w).
if nargin < 2 || isempty(state), state = struct(); end
if nargin >= 3 && ~isempty(M)
    % model given
elseif isstruct(car) && isfield(car, 'parts') && isfield(car, 'kin')
    M = car;
else
    M = cadModel(car);
end

s = struct();
s.roll_deg  = getfield_or(state, 'roll_deg', 0);
s.pitch_deg = getfield_or(state, 'pitch_deg', 0);
s.heave_mm  = getfield_or(state, 'heave_mm', 0);
s.yaw_deg   = getfield_or(state, 'yaw_deg', 0);
s.x_mm      = getfield_or(state, 'x_mm', M.cg(1));
s.y_mm      = getfield_or(state, 'y_mm', M.cg(2));
trv = getfield_or(state, 'travel_mm', [0 0 0 0]); trv = trv(:)';
if numel(trv) == 1, trv = trv * [1 1 1 1]; end
if numel(trv) == 2, trv = [trv(1) trv(1) trv(2) trv(2)]; end
s.travel_mm = trv;
s.steer_deg = getfield_or(state, 'steer_deg', 0);
if isfield(state, 'rack_mm') && ~isempty(state.rack_mm)
    s.rack_mm = state.rack_mm;
else
    s.rack_mm = s.steer_deg / M.steer.degPerMm;
end
s.rack_mm = max(min(s.rack_mm, M.steer.rackTravel_mm / 2), -M.steer.rackTravel_mm / 2);   % the rack cannot leave its travel

cg = M.cg(:);
Tbody = trans([s.x_mm; s.y_mm; cg(3) + s.heave_mm]) * rotz(s.yaw_deg) * roty(s.pitch_deg) * rotx(-s.roll_deg) * trans(-cg);
Rbody = Tbody(1:3, 1:3);
Fm = diag([-1 1 1 1]);

P = struct();
P.state = s;
P.Tbody = Tbody;
P.T = struct('chassis', Tbody);
P.corner = struct();
axleCP = struct('front', nan(2, 2), 'rear', nan(2, 2)); axleIC = axleCP; axleOk = struct('front', true, 'rear', true);
axleX = struct('front', 0, 'rear', 0); axleZg = struct('front', 0, 'rear', 0);

for k = 1:4
    c = M.corners{k}; hp = M.hp.(c); d = M.d.(c); kin = M.kin.(c);
    sg = M.sgn(k);
    thetaL = interp1(kin.travel_mm, kin.thetaL, s.travel_mm(k), 'linear', 'extrap');
    if k <= 2, rack = sg * s.rack_mm; else, rack = 0; end
    [pose, flags] = solveCornerPose(hp, d, thetaL, rack);
    ok = flags.converged;

    % ---- rigid transforms, hardpoint frame ----
    T = struct();
    T.lower = rotAbout(hp.lower.axisPoint, hp.lower.axisDir, pose.thetaL);
    T.upper = rotAbout(hp.upper.axisPoint, hp.upper.axisDir, pose.thetaU);
    Ru = rodriguesMatrix(pose.kingpinDir, pose.thetaSpin) * pose.Rbase;
    T.upright = [Ru, pose.UBJ(:) - Ru * hp.upper.ballJoint0(:); 0 0 0 1];
    T.wheel = T.upright;
    T.tierod = alignRod(hp.tie.inner0, hp.tie.outer0, pose.TRI, pose.TRO);
    pin = []; bcArm = []; damArm = []; thetaBc = NaN;
    if isfield(hp, 'pushrod') && isfield(hp, 'bellcrank') && isfield(hp, 'damper')
        pin = getPushrodInboardPoint(hp, pose);
        [thetaBc, ~, convBc] = solveBellcrank(hp, d, pin);
        ok = ok && convBc;
        bcArm = rotatePointAboutAxis(hp.bellcrank.pushrodArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
        damArm = rotatePointAboutAxis(hp.bellcrank.damperArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
        T.pushrod = alignRod(hp.pushrod.inboardOnArm, hp.bellcrank.pushrodArmPoint0, pin, bcArm);
        T.bellcrank = rotAbout(hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
        T.damper = alignRod(hp.damper.chassisPoint, hp.bellcrank.damperArmPoint0, hp.damper.chassisPoint, damArm);
    end
    fn = fieldnames(T);
    for j = 1:numel(fn)
        P.T.([bodyName(fn{j}) '_' c]) = Tbody * (Fm * T.(fn{j}) * Fm);
    end

    % ---- posed points and directions, world frame ----
    R = hp.wheel.staticRadius;
    zG = pose.wheelCenter(3) - R;                              % local ground in the chassis frame (moves with travel)
    contact = [pose.wheelCenter(1), pose.wheelCenter(2), zG];
    % front-view instant centre (the same construction as computeRollCenterFV)
    station = contact;
    [pU, dU, degU] = swingArmLine2D(hp.upper.axisPoint, hp.upper.axisDir, pose.UBJ, [2 3], station);
    [pL, dL, degL] = swingArmLine2D(hp.lower.axisPoint, hp.lower.axisDir, pose.LBJ, [2 3], station);
    [icYZ, par] = lineIntersect2D(pU, dU, pL, dL);
    icOk = ~(degU || degL || par);
    IC = [pose.wheelCenter(1), icYZ(1), icYZ(2)];

    q = struct();
    q.converged = ok; q.thetaL = pose.thetaL; q.thetaU = pose.thetaU; q.thetaSpin = pose.thetaSpin; q.rack_mm = rack; q.thetaBc = thetaBc;
    q.wheelCenter = toWorld(pose.wheelCenter, Tbody);
    q.contactPatch = toWorld(contact, Tbody);
    q.UBJ = toWorld(pose.UBJ, Tbody); q.LBJ = toWorld(pose.LBJ, Tbody);
    q.TRO = toWorld(pose.TRO, Tbody); q.TRI = toWorld(pose.TRI, Tbody);
    q.IC = toWorld(IC, Tbody); q.icConverged = icOk;
    q.ICchassis = IC; q.contactChassis = contact;                  % hardpoint frame, for the axle construction
    if ~isempty(pin), q.pushrodIn = toWorld(pin, Tbody); q.bellcrankArm = toWorld(bcArm, Tbody); q.damperArm = toWorld(damArm, Tbody); end
    a = dirWorld(pose.spinAxis, Rbody);
    q.spinAxis = a;
    q.kingpinDir = dirWorld(pose.kingpinDir, Rbody);
    up = [0 0 1];
    fwd = sg * cross(a, up); fwd(3) = 0;
    if norm(fwd) < 1e-9, fwd = Rbody(:, 1)'; fwd(3) = 0; end
    fwd = fwd / norm(fwd);
    q.heading = fwd; q.leftDir = cross(up, fwd); q.up = up;
    [q.camber_deg, q.toe_deg] = computeCamberToe(pose.spinAxis, hp.side);
    q.camberGround_deg = q.camber_deg + sg * s.roll_deg;          % transientDerivs: gam = camCh + sg * phi (SAE per wheel)
    q.steer_deg = computeSteerAngle(pose.spinAxis);
    P.corner.(c) = q;

    if k <= 2, axn = 'front'; else, axn = 'rear'; end
    axleCP.(axn)(2 - mod(k, 2), :) = contact(2:3);                 % row 1 = left, row 2 = right
    axleIC.(axn)(2 - mod(k, 2), :) = icYZ;
    axleOk.(axn) = axleOk.(axn) && ok && icOk;
    axleX.(axn) = axleX.(axn) + 0.5 * pose.wheelCenter(1);
    axleZg.(axn) = axleZg.(axn) + 0.5 * zG;
end

% ---- roll centres: where the two contact-patch -> instant-centre lines meet ----
P.axle = struct();
for axn = {'front', 'rear'}
    an = axn{1};
    cp = axleCP.(an); ic = axleIC.(an);
    A = struct('converged', axleOk.(an), 'RC', nan(1, 3), 'rcHeight_mm', NaN, 'rcChassis', nan(1, 3));
    if axleOk.(an)
        [rc, par] = lineIntersect2D(cp(1, :), ic(1, :) - cp(1, :), cp(2, :), ic(2, :) - cp(2, :));
        if par
            [rc, par] = lineIntersect2D(cp(1, :), ic(1, :) - cp(1, :), [0 0], [0 1]);     % one side only: cut the centreline
        end
        if ~par
            rcC = [axleX.(an), rc(1), rc(2)];
            A.rcChassis = rcC;
            A.RC = toWorld(rcC, Tbody);
            A.rcHeight_mm = rc(2) - axleZg.(an);
        end
    end
    if strcmp(an, 'front'), cl = 'FL'; cr = 'FR'; else, cl = 'RL'; cr = 'RR'; end
    A.ICL = P.corner.(cl).IC; A.ICR = P.corner.(cr).IC;
    A.contactL = P.corner.(cl).contactPatch; A.contactR = P.corner.(cr).contactPatch;
    A.UBJL = P.corner.(cl).UBJ; A.UBJR = P.corner.(cr).UBJ; A.LBJL = P.corner.(cl).LBJ; A.LBJR = P.corner.(cr).LBJ;
    P.axle.(an) = A;
end
end

% =========================================================================
function n = bodyName(f)
switch f
    case 'lower', n = 'lower_arm';
    case 'upper', n = 'upper_arm';
    otherwise, n = f;
end
end

function T = rotAbout(axisPoint, axisDir, thetaDeg)
p = axisPoint(:);
R = rodriguesMatrix(axisDir, thetaDeg);
T = [R, p - R * p; 0 0 0 1];
end

function T = alignRod(a0, b0, a1, b1)
% rigid transform taking the reference rod a0->b0 onto the posed rod a1->b1 (anchored at a)
R = alignVectorsRotationMatrix(b0(:) - a0(:), b1(:) - a1(:));
T = [R, a1(:) - R * a0(:); 0 0 0 1];
end

function T = trans(v)
T = eye(4); T(1:3, 4) = v(:);
end

function T = rotx(a)
c = cosd(a); s = sind(a);
T = [1 0 0 0; 0 c -s 0; 0 s c 0; 0 0 0 1];
end

function T = roty(a)
c = cosd(a); s = sind(a);
T = [c 0 s 0; 0 1 0 0; -s 0 c 0; 0 0 0 1];
end

function T = rotz(a)
c = cosd(a); s = sind(a);
T = [c -s 0 0; s c 0 0; 0 0 1 0; 0 0 0 1];
end

function pw = toWorld(pHp, Tbody)
% hardpoint-frame point -> body frame (X -> -x) -> world
pb = [-pHp(1); pHp(2); pHp(3); 1];
pw = (Tbody * pb)'; pw = pw(1:3);
end

function dw = dirWorld(dHp, Rbody)
db = [-dHp(1); dHp(2); dHp(3)];
dw = (Rbody * db)'; dw = dw / max(norm(dw), 1e-12);
end
