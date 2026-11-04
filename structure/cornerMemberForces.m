function F = cornerMemberForces(hp, d, pose, tyreForce, opts)
%CORNERMEMBERFORCES Member and pickup loads of one corner at one pose under
% one tyre force (14 Oct 2026) - the classical suspension-loads
% calculation on the suite's hardpoints:
%   1. the UPRIGHT in static equilibrium under the tyre force: the two
%      upper-wishbone legs and the tie rod / toe link are two-force
%      members (axial), the lower ball joint carries a full 3-D force
%      (the pushrod on the lower arm reacts the out-of-plane part) - six
%      equations, six unknowns;
%   2. each WISHBONE as a rigid body: the pushrod force from the moment
%      about the pivot axis, then the two pivot reactions (the component
%      along the axis shared equally - the one static indeterminacy of two
%      spherical pivots on a line); each leg's AXIAL force is the pivot
%      reaction's component along the leg, the rest is pivot shear;
%   3. the ROCKER: damper force from the moment about the rocker axis,
%      rocker pivot reaction, damper chassis load.
% Sign convention: a member force > 0 is TENSION. Loads "on the chassis"
% are the forces the suspension applies to the frame at each pickup
% (car frame, N).
%
%   F = cornerMemberForces(hp, d, pose, tyreForce)
%   F = cornerMemberForces(hp, d, pose, tyreForce, opts)
%     hp, d      the corner's hardpoints and deriveCornerGeometry(hp)
%     pose       solveCornerPose output at the loaded travel / steer
%     tyreForce  [Fx Fy Fz] (N) on the tyre from the road, car frame
%     opts.FxAtWheelCentre  true: Fx acts at the wheel centre (inboard
%                drive / brake through the half shaft); default false (at
%                the contact patch: outboard brakes)
%   F.members: struct with upperFront, upperRear, lowerFront, lowerRear,
%     tieRod, pushrod, damper (N, tension +) and .lengths_mm
%   F.pivots: forces ON THE CHASSIS at upper front/rear, lower front/rear
%     mounts (1x3 each), the tie-rod inner (rack), the rocker pivot, the
%     damper chassis mount; .pivotShear_N (transverse part at each leg's
%     mount: bending at the pickup)
%   F.ballJoints: force on the upright at the upper / lower ball joint and
%     the tie-rod outer (1x3) and their magnitudes (for the rod ends)
%   F.ok: false when the upright system is singular (parallel legs)
if nargin < 5 || isempty(opts), opts = struct(); end
atWC = getfield_or(opts, 'FxAtWheelCentre', false);
u = @(v) v(:)' / max(norm(v), 1e-12);
UBJ = pose.UBJ(:)'; LBJ = pose.LBJ(:)'; TRO = pose.TRO(:)'; TRI = pose.TRI(:)'; WC = pose.wheelCenter(:)';
cp = [WC(1), WC(2), WC(3) - hp.wheel.staticRadius];
Fx = [tyreForce(1) 0 0]; Fyz = [0 tyreForce(2) tyreForce(3)];
if atWC, Px = WC; else, Px = cp; end
legsU = wishboneLegPoints(hp.upper); legsL = wishboneLegPoints(hp.lower);
eUF = u(legsU(1, :) - UBJ); eUR = u(legsU(2, :) - UBJ); eT = u(TRI - TRO);
% ---- 1. upright: moments about the LBJ (the lower ball-joint force drops out)
ML = cross(cp - LBJ, Fyz) + cross(Px - LBJ, Fx);
A = [cross(UBJ - LBJ, eUF)', cross(UBJ - LBJ, eUR)', cross(TRO - LBJ, eT)'];
F.ok = rcond(A) > 1e-10;
if F.ok, x = A \ (-ML'); else, x = pinv(A) * (-ML'); end
fUF = x(1); fUR = x(2); fT = x(3);
FL = -(Fx + Fyz + fUF * eUF + fUR * eUR + fT * eT);          % force on the upright at the LBJ
FU = fUF * eUF + fUR * eUR;                                  % force on the upright at the UBJ
% ---- 2. the wishbones
pushOn = getfield_or(hp.pushrod, 'attachedTo', 'lower');
PO = getPushrodInboardPoint(hp, pose);
thetaBc = solveBellcrank(hp, d, PO);
RP = rotatePointAboutAxis(hp.bellcrank.pushrodArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
RD = rotatePointAboutAxis(hp.bellcrank.damperArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
eP = u(RP - PO);
[fP, RLf, RLr, shL] = wishbone(hp.lower, legsL, LBJ, -FL, strcmp(pushOn, 'lower'), PO, eP);
[fP2, RUf, RUr, shU] = wishbone(hp.upper, legsU, UBJ, -FU, strcmp(pushOn, 'upper'), PO, eP);
if strcmp(pushOn, 'upper'), fP = fP2; end
% ---- 3. the rocker and damper
DC = hp.damper.chassisPoint(:)'; eD = u(DC - RD); piv = hp.bellcrank.pivot(:)'; uR = u(hp.bellcrank.axisDir);
mP = dot(cross(RP - piv, -fP * eP), uR); mD = dot(cross(RD - piv, eD), uR);
if abs(mD) < 1e-9, fD = NaN; else, fD = -mP / mD; end
Rpiv = fP * eP - fD * eD;                                     % force the pivot puts ON THE ROCKER (rocker equilibrium)
% ---- pack
F.members = struct('upperFront', legAxial(RUf, legsU(1, :), UBJ), 'upperRear', legAxial(RUr, legsU(2, :), UBJ), ...
    'lowerFront', legAxial(RLf, legsL(1, :), LBJ), 'lowerRear', legAxial(RLr, legsL(2, :), LBJ), ...
    'tieRod', fT, 'pushrod', fP, 'damper', fD);
F.members.lengths_mm = struct('upperFront', norm(legsU(1, :) - UBJ), 'upperRear', norm(legsU(2, :) - UBJ), ...
    'lowerFront', norm(legsL(1, :) - LBJ), 'lowerRear', norm(legsL(2, :) - LBJ), 'tieRod', norm(TRI - TRO), ...
    'pushrod', norm(RP - PO), 'damper', norm(DC - RD));
F.pivots = struct('upperFront', -RUf, 'upperRear', -RUr, 'lowerFront', -RLf, 'lowerRear', -RLr, ...
    'tieRodInner', -fT * eT, 'rockerPivot', -Rpiv, 'damperChassis', -fD * eD);   % 4 Nov 2026: -Rpiv (was +Rpiv, the force on the rocker; magnitudes unchanged)
F.pivotShear_N = struct('upperFront', shU(1), 'upperRear', shU(2), 'lowerFront', shL(1), 'lowerRear', shL(2));
F.ballJoints = struct('upper', FU, 'lower', FL, 'tieRodOuter', fT * eT, ...
    'upper_N', norm(FU), 'lower_N', norm(FL), 'tieRodOuter_N', abs(fT));
F.tyreForce = tyreForce; F.contactPatch = cp;
end

function [fP, Rf, Rr, shear] = wishbone(arm, legs, BJ, Fbj, hasPushrod, PO, eP)
% rigid-arm equilibrium: force Fbj on the arm at the ball joint, pushrod
% f_P e_P at PO (when attached), pivot reactions Rf / Rr at the two mounts.
% The along-axis split (the one static indeterminacy of two spherical pivots
% on a line) follows the legs' axial forces - the load at the ball joint
% resolved onto the two leg directions (4 Nov 2026 review: the old equal
% split contradicted the upright solve, which treats the upper legs as
% two-force members, and moved up to 1 kN between RUFAI and RURAI). For a
% two-force arm this reproduces the upright solve's leg forces exactly.
mf = legs(1, :); mr = legs(2, :); ax = (mr - mf) / norm(mr - mf);
fP = 0;
if hasPushrod
    num = dot(cross(BJ - mf, Fbj), ax); den = dot(cross(PO - mf, eP), ax);
    if abs(den) > 1e-9, fP = -num / den; end
end
Fp = hasPushrod * fP * eP; Pp = PO;
% unknowns [Rf(3) Rr(3)]: force balance (3), moment about mf (3, one redundant along ax), axial split (1)
I3 = eye(3); S = @(v) [0 -v(3) v(2); v(3) 0 -v(1); -v(2) v(1) 0];
Q = Fbj + Fp; ef = (mf - BJ) / norm(mf - BJ); er = (mr - BJ) / norm(mr - BJ);
ab = [ef(:) er(:)] \ Q(:); cf = ab(1) * dot(ef, ax); cr = ab(2) * dot(er, ax);
if abs(cf + cr) > 1e-9 * max(1, norm(Q)), wf = cf / (cf + cr); else, wf = 0.5; end
Aeq = [I3, I3; zeros(3), S(mr - mf); ax * (1 - wf), -ax * wf];
beq = [-(Fbj + Fp)'; -(cross(BJ - mf, Fbj) + cross(Pp - mf, Fp))'; 0];
R = Aeq \ beq;                                                   % 7 x 6 overdetermined only by the redundant axial moment row: consistent
Rf = R(1:3)'; Rr = R(4:6)';
shear = [transverse(Rf, mf, BJ), transverse(Rr, mr, BJ)];
end

function f = legAxial(R, mount, BJ)
e = (mount - BJ) / norm(mount - BJ);
f = dot(R, e);                                                   % tension +: the chassis pulls the arm toward the mount
end

function s = transverse(R, mount, BJ)
e = (mount - BJ) / norm(mount - BJ);
s = norm(R - dot(R, e) * e);
end
