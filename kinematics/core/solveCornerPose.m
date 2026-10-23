function [pose, flags] = solveCornerPose(hp, d, thetaL, rackDisp, guess)
%SOLVECORNERPOSE Closed-form double-wishbone + tie-rod/toe-link corner pose
%   for a lower-wishbone rotation thetaL (deg, the independent "bump"
%   parameter) and a rack / toe-link displacement rackDisp (mm).
%
%   CLOSED FORM (8 Oct 2026, adopted from the rebuilt FSAE_Suspension_Sim of
%   29 Sep 2026): both loop closures are circle-sphere intersections solved
%   analytically -
%     1) Rotate the lower ball joint about the lower wishbone axis by thetaL.
%     2) The upper ball joint moves on a circle about the upper axis; the
%        rigid kingpin length |UBJ - LBJ| picks the angle on that circle:
%        A cos(phi) + B sin(phi) = C  (circleAngle).
%     3) The upright is aligned to the new kingpin axis and spun about it;
%        the rigid tie-rod length picks the spin angle, the same way.
%   Link lengths close to round-off (1e-12 mm) and there is no root search,
%   so a sweep cannot jump branch: circleBranch fixes each closure's branch
%   at the reference pose (thetaL = 0, rack = 0, where the angles are zero)
%   and the same branch is used at every pose. The old iterative solver
%   (robustFzero with continuation seeds) is kept as solveCornerPoseIterative
%   for the equivalence test tests/kinematics/test_closedForm.m.
%
%   The interface and the pose struct are unchanged: thetaU and thetaSpin
%   are the same angles the iterative solver reported (rotation about the
%   upper axis per rotatePointAboutAxis, and spin about the kingpin per
%   uprightTransformPoint), Rbase the same alignment matrix, so every
%   downstream metric, grid, packaging check and viewer works as before.
%   guess is accepted for compatibility and ignored. A pose that cannot
%   close (geometric lock-out / over-articulation) is returned at the
%   nearest-to-closure angle with flags.converged = false and a warning, as
%   before: never treat its metrics as data.
if nargin < 4 || isempty(rackDisp), rackDisp = 0; end
if nargin < 5, guess = []; end %#ok<NASGU>
flags = struct('converged', true, 'warnings', {{}});

LBJ0 = hp.lower.ballJoint0(:)'; UBJ0 = hp.upper.ballJoint0(:)';
LBJ = rotatePointAboutAxis(LBJ0, hp.lower.axisPoint, hp.lower.axisDir, thetaL);

% ---- 1. upper ball joint: circle about the upper axis, fixed kingpin length
u = hp.upper.axisDir(:)' / norm(hp.upper.axisDir);
ap = hp.upper.axisPoint(:)';
cU = ap + dot(UBJ0 - ap, u) * u;                       % circle centre (UBJ0 projected on the axis)
rU = norm(UBJ0 - cU);
e1 = (UBJ0 - cU) / rU; e2 = cross(u, e1);              % e2 = the +theta direction of rotatePointAboutAxis
kp2 = d.kingpinLength0^2;
[A, B, C] = circleCoeffs(cU - LBJ, rU, e1, e2, kp2);
[A0, B0, C0] = circleCoeffs(cU - LBJ0, rU, e1, e2, kp2);
branchU = circleBranch(A0, B0, C0);
phi = circleAngle(A, B, C, branchU);
if ~isfinite(phi)
    flags.converged = false;
    flags.warnings{end+1} = sprintf('Upper wishbone: kingpin length not reachable at thetaL=%.2f deg (over-articulation).', thetaL);
    phi = circleFallbackAngle(A, B, C);
end
UBJ = cU + rU * (cos(phi) * e1 + sin(phi) * e2);
thetaU = rad2deg(phi);
residU = norm(UBJ - LBJ) - d.kingpinLength0;

% ---- 2. kingpin axis and the upright's base alignment
refAxis = LBJ0 - UBJ0;
curAxisRaw = LBJ - UBJ;
kingLen = norm(curAxisRaw);
if kingLen < 1e-6
    flags.converged = false;
    flags.warnings{end+1} = 'Kingpin axis length ~0: singular upright orientation.';
    curAxisN = [0 0 1];
else
    curAxisN = curAxisRaw / kingLen;
end
Rbase = alignVectorsRotationMatrix(refAxis, curAxisN);
% assembly-mode guard (review R2-S1): a physical pose keeps the kingpin
% within 60 deg of its reference direction (the branch rule above already
% rejects the folded root; this catches a sweep that ran into it)
kingpinTiltDeg = acosd(max(min(dot(refAxis / norm(refAxis), curAxisN), 1), -1));
if kingpinTiltDeg > 60
    flags.converged = false;
    flags.warnings{end+1} = sprintf(['Kingpin axis tilted %.0f deg from its reference at thetaL=%.2f deg ', ...
        '(flipped/over-rotated assembly branch) - not a physical pose of this linkage.'], kingpinTiltDeg, thetaL);
end

% ---- 3. spin about the kingpin: fixed tie-rod / toe-link length
TRI_cur = hp.tie.inner0(:)' + rackDisp * hp.tie.rackAxisDir(:)';
q = (Rbase * (hp.tie.outer0(:) - UBJ0(:)))';              % tie-rod outer point, aligned, relative to UBJ
a = curAxisN;
qPar = dot(q, a) * a; qPerp = q - qPar;
Dv = UBJ + qPar - TRI_cur;
tr2 = d.tieRodLength0^2;
A = 2 * dot(Dv, qPerp); B = 2 * dot(Dv, cross(a, qPerp)); C = tr2 - dot(Dv, Dv) - dot(qPerp, qPerp);
% the branch is fixed at the reference pose (Rbase = I, UBJ = UBJ0, rack 0)
a0 = refAxis / norm(refAxis);
q0 = hp.tie.outer0(:)' - UBJ0; qPar0 = dot(q0, a0) * a0; qPerp0 = q0 - qPar0;
D0 = UBJ0 + qPar0 - hp.tie.inner0(:)';
A0 = 2 * dot(D0, qPerp0); B0 = 2 * dot(D0, cross(a0, qPerp0)); C0 = tr2 - dot(D0, D0) - dot(qPerp0, qPerp0);
psi = circleAngle(A, B, C, circleBranch(A0, B0, C0));
if ~isfinite(psi)
    flags.converged = false;
    flags.warnings{end+1} = sprintf('Tie rod/toe link: length not reachable at thetaL=%.2f deg, rack=%.2f mm.', thetaL, rackDisp);
    psi = circleFallbackAngle(A, B, C);
end
thetaSpin = rad2deg(psi);                                  % rotation about curAxisN, as rodriguesMatrix applies it

TRO = uprightTransformPoint(hp.tie.outer0, UBJ0, UBJ, Rbase, curAxisN, thetaSpin);
wheelCenter = uprightTransformPoint(hp.wheel.center0, UBJ0, UBJ, Rbase, curAxisN, thetaSpin);
residSpin = norm(TRO - TRI_cur) - d.tieRodLength0;

% reference spin axis for SAE static camber c (negative = top inboard) on
% THIS side (review R3-S1): left [0, cos c, -sin c], right [0, cos c, +sin c]
sLR = 1 - 2 * strcmpi(hp.side, 'R');
spinAxis0 = [0, cosd(hp.wheel.staticCamber0), -sLR * sind(hp.wheel.staticCamber0)];
spinAxisCur = uprightTransformDir(spinAxis0, Rbase, curAxisN, thetaSpin);

pose = struct();
pose.thetaL = thetaL; pose.thetaU = thetaU; pose.thetaSpin = thetaSpin; pose.rackDisp = rackDisp;
pose.UBJ = UBJ; pose.LBJ = LBJ; pose.TRO = TRO; pose.TRI = TRI_cur;
pose.wheelCenter = wheelCenter; pose.spinAxis = spinAxisCur;
pose.kingpinDir = curAxisN; pose.Rbase = Rbase;
pose.residuals = struct('kingpin', residU, 'tieRod', residSpin);
end

function [A, B, C] = circleCoeffs(dv, r, e1, e2, len2)
% |dv + r (cos a e1 + sin a e2)|^2 = len2  ->  A cos a + B sin a = C
A = 2 * r * dot(dv, e1);
B = 2 * r * dot(dv, e2);
C = len2 - dot(dv, dv) - r^2;
end
