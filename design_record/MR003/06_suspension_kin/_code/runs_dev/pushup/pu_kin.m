function K = pu_kin(c, rp, PO0, mode, z)
%PU_KIN Exact actuation kinematics with the pushrod outer point on the UPRIGHT (or on the lower arm) - SHADOW runs/_dev/pushup, 21 Nov 2026.
%   K = pu_kin(c, rp, PO0, mode, z)   mode 'upright': PO0 is fixed in the upright frame (origin LBJ, e1 LBJ->UBJ, e2 toward TRO);
%                                      mode 'arm': PO0 is fixed to the lower wishbone (suite convention; validation of this function)
%   Wheel travel z (mm, default -30:2.5:30, steer 0). Rocker = rigid body on the axis p1->p2 with c.rocker.pushrod / .damper; rod length = |rocker.pushrod - PO0|.
%   K: z, PO (n x 3), phi (rad), L (damper eye-to-eye), MR (-dL/dz), MR0, prog = MR(+25)/MR(-25), usable travel in the damper stroke, transmission angle
%   (90 - angle between the rod and the arm tangent; min), rod / damper out-of-plane to the rocker plane (max), levers.
if nargin < 5 || isempty(z), z = (-30:2.5:30)'; end
P = solveTravelR(c, z, 0); n = numel(z); i0 = find(abs(z) < 1e-9, 1);
LBJ = P.LBJ; UBJ = P.UBJ; TRO = P.TRO; un = @(v) v ./ vecnorm(v, 2, 2);
if strcmp(mode, 'upright')
    [o0, R0] = frameU(LBJ(i0, :), UBJ(i0, :), TRO(i0, :)); loc = (PO0 - o0) * R0;
    PO = zeros(n, 3); for i = 1:n, [oi, Ri] = frameU(LBJ(i, :), UBJ(i, :), TRO(i, :)); PO(i, :) = oi + loc * Ri'; end
else
    cc = c; cc.pushrod.outer = PO0; Pa = solveTravelR(cc, z, 0); PO = Pa.PO;
end
a = c.rocker.p2 - c.rocker.p1; a = a / norm(a); o = c.rocker.p1; K0 = c.rocker.pushrod; D0 = c.rocker.damper; eye = c.damper.chassis; Lr = norm(K0 - PO0);
rot = @(p, t) o + (p - o) * cos(t) + cross(a, p - o) * sin(t) + ((p - o) * a') * a * (1 - cos(t));
phi = zeros(n, 1); prev = 0;
for i = [i0:n, i0 - 1:-1:1]
    if i == i0 - 1, prev = 0; end
    f = @(t) norm(rot(K0, t) - PO(i, :)) - Lr;
    try, t = fzero(f, prev + [-0.4 0.4]); catch, t = fzero(f, prev); end
    phi(i) = t; prev = t;
end
Kp = zeros(n, 3); Dp = Kp; for i = 1:n, Kp(i, :) = rot(K0, phi(i)); Dp(i, :) = rot(D0, phi(i)); end
L = vecnorm(Dp - eye, 2, 2); MR = -gradient(L, z);
lev = @(p) norm((p - o) - ((p - o) * a') * a);
rod = un(Kp - PO); tang = un(cross(repmat(a, n, 1), Kp - o, 2)); trans = 90 - acosd(min(abs(sum(rod .* tang, 2)), 1));
oopR = asind(min(abs(rod * a'), 1)); dd = un(Dp - eye); oopD = asind(min(abs(dd * a'), 1));
Lext = rp.damperLengthExtended; Lc = Lext - rp.damperStroke; inS = L <= Lext + 1e-9 & L >= Lc - 1e-9;
zz = z(inS); if isempty(zz), ut = 0; else, ut = max(zz) - min(zz); end
iP = find(abs(z - 25) < 1e-9, 1); iM = find(abs(z + 25) < 1e-9, 1);
K = struct('z', z, 'PO', PO, 'phi', phi, 'L', L, 'MR', MR, 'MR0', MR(i0), 'prog', MR(iP) / MR(iM), 'usable', ut, 'transMin', min(trans), ...
    'oopRod', max(oopR), 'oopDamper', max(oopD), 'levRod', lev(K0), 'levDamper', lev(D0), 'rideL', L(i0), 'Lext', Lext, 'Lc', Lc, ...
    'POvsLBJ', max(vecnorm((PO - PO(i0, :)) - (LBJ - LBJ(i0, :)), 2, 2)));
end
function [o, R] = frameU(L, U, T)
e1 = (U - L) / norm(U - L); v = T - L; e2 = v - (v * e1') * e1; e2 = e2 / norm(e2); e3 = cross(e1, e2); o = L; R = [e1' e2' e3'];
end
