function pose = solveCornerR(c, thetaL, rack)
%SOLVECORNERR Vectorised closed-form corner kinematics on the RANKED
% optimizer's corner struct (ball joint + two inboard mounts per wishbone,
% tie rod, optional pushrod / rocker / damper; see hpToCorner.m). All N
% poses (thetaL in rad, rack in mm along +Y) are solved at once: every loop
% closure is a circle-sphere intersection (circleAngle). Poses with no
% solution are NaN and flagged in pose.valid. Ported from the rebuilt
% FSAE_Suspension_Sim (29 Sep 2026) on 8 Oct 2026; the per-pose suite
% solver (kinematics/core/solveCornerPose.m) is the same mathematics on the
% suite's own hardpoint struct.
thetaL = thetaL(:);
rack = rack(:) .* ones(size(thetaL));
n = numel(thetaL);
[cL, uL] = armAxis(c.lower);
LBJ = rotAbout(c.lower.bj, cL, uL, thetaL);
[cU, uU] = armAxis(c.upper);
cU = cU + ((c.upper.bj - cU) * uU.') * uU;
rU = norm(c.upper.bj - cU);
e1 = (c.upper.bj - cU) / rU;
e2 = cross(uU, e1);
kp2 = sum((c.upper.bj - c.lower.bj).^2);
[A, B, C] = circleCoeffs(cU - LBJ, rU, e1, e2, kp2, 'rows');
[A0, B0, C0] = circleCoeffs(cU - c.lower.bj, rU, e1, e2, kp2, 'rows');
phi = circleAngle(A, B, C, circleBranch(A0, B0, C0));
UBJ = cU + rU * (cos(phi) .* e1 + sin(phi) .* e2);
k0 = unitRows(c.upper.bj - c.lower.bj);
k = unitRows(UBJ - LBJ);
ax = cross(repmat(k0, n, 1), k, 2);
alignAngle = atan2(vecnorm(ax, 2, 2), k * k0.');
ax = unitRows(ax);
ax(~isfinite(ax)) = 0;
align = @(v) rotVec(repmat(v, n, 1), ax, alignAngle);
qT = align(c.tie.outer - c.lower.bj);
qPar = sum(qT .* k, 2) .* k;
qPerp = qT - qPar;
TRI = c.tie.inner + rack .* [0 1 0];
D = LBJ + qPar - TRI;
tr2 = sum((c.tie.outer - c.tie.inner).^2);
A = 2 * sum(D .* qPerp, 2);
B = 2 * sum(D .* cross(k, qPerp, 2), 2);
C = tr2 - sum(D.^2, 2) - sum(qPerp.^2, 2);
D0 = c.tie.outer - c.tie.inner;
qP0 = (c.tie.outer - c.lower.bj) - ((c.tie.outer - c.lower.bj) * k0.') * k0;
branch = circleBranch(2 * D0 * qP0.', 2 * D0 * cross(k0, qP0).', tr2 - sum(D0.^2) - sum(qP0.^2));
psi = circleAngle(A, B, C, branch);
upright = @(v) rotVec(align(v), k, psi);
pose.thetaL = thetaL;
pose.rack = rack;
pose.LBJ = LBJ;
pose.UBJ = UBJ;
pose.TRI = TRI;
pose.TRO = LBJ + upright(c.tie.outer - c.lower.bj);
pose.WC = LBJ + upright(c.wheel.center - c.lower.bj);
pose.spin = upright(c.wheel.spin);
pose.valid = all(isfinite(pose.WC), 2);
if isfield(c, 'rocker')
    % 17 Nov 2026 (user: "push AND pull rods"): c.pushrod.arm = 'upper' makes it a PULLROD: its outer end rides on
    % the upper wishbone (rotated by phi about the upper axis); default 'lower' = pushrod on the lower wishbone
    pose.thetaU = phi;
    if strcmpi(getfield_or(c.pushrod, 'arm', 'lower'), 'upper'), pose = solveActuation(c, pose, cU, uU, phi);
    else, pose = solveActuation(c, pose, cL, uL, thetaL); end
end
end

function pose = solveActuation(c, pose, cL, uL, th)
PO = rotAbout(c.pushrod.outer, cL, uL, th);
u = unitRows(c.rocker.p2 - c.rocker.p1);
cc = c.rocker.p1 + ((c.rocker.pushrod - c.rocker.p1) * u.') * u;
r = norm(c.rocker.pushrod - cc);
e1 = (c.rocker.pushrod - cc) / r;
e2 = cross(u, e1);
len2 = sum((c.rocker.pushrod - c.pushrod.outer).^2);
[A, B, C] = circleCoeffs(cc - PO, r, e1, e2, len2, 'rows');
[A0, B0, C0] = circleCoeffs(cc - c.pushrod.outer, r, e1, e2, len2, 'rows');
beta = circleAngle(A, B, C, circleBranch(A0, B0, C0));
pose.PO = PO;
pose.RP = cc + r * (cos(beta) .* e1 + sin(beta) .* e2);
pose.RD = rotAbout(c.rocker.damper, cc, u, beta);
pose.damperLength = vecnorm(pose.RD - c.damper.chassis, 2, 2);
pose.valid = pose.valid & isfinite(pose.damperLength);
end

function [cc, u] = armAxis(arm)
cc = arm.mf;
u = unitRows(arm.mr - arm.mf);
end


function P = rotAbout(P, cc, u, theta)
v = P - cc;
vPar = (v * u.') .* u;
vPerp = v - vPar;
P = cc + vPar + cos(theta) .* vPerp + sin(theta) .* cross(repmat(u, size(vPerp, 1), 1), vPerp, 2);
end

function v = rotVec(v, ax, ang)
v = v .* cos(ang) + cross(ax, v, 2) .* sin(ang) + ax .* sum(ax .* v, 2) .* (1 - cos(ang));
end

