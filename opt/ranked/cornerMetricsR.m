function m = cornerMetricsR(c, pose)
%CORNERMETRICSR Wheel and linkage metrics for every pose of a ranked left
% corner. Signs (SAE, left wheel): camber < 0 top inboard; toe > 0 TOE-IN
% (note: the suite's sweep reports toe-OUT positive); caster > 0 kingpin
% top rearward; KPI > 0 top inboard; scrub > 0 kingpin meets the ground
% inboard of the contact patch; trail > 0 it meets the ground ahead of it.
% Roll-centre height from the ground under the tyre. svSlopeCP / svSlopeWC:
% side-view slopes (dz/dx) from the contact patch / wheel centre to the
% side-view instant centre.
% Contact patch: the SUITE's definition - directly below the wheel centre
% on the ground plane (wheel centre z - tyre radius, which moves with the
% travel), as kinematics/metrics/computeRollCenterFV.m and
% computeScrubCasterTrail.m use it, so RC height, scrub and trail here are
% the same numbers as the dashboards and the design targets. (The rebuilt
% FSAE_Suspension_Sim took the lowest point of the cambered rigid disc,
% R*sin(camber) further out - 6 mm of scrub at -1.5 deg; a real tyre
% flattens under the wheel centre.)
s = pose.spin;
m.travel = pose.WC(:,3) - c.wheel.center(3);
m.camber = -asind(s(:,3));
m.toe = -atan2d(s(:,1), s(:,2));
m.cp = pose.WC - [0 0 c.wheel.radius];
k = unit(pose.UBJ - pose.LBJ);
m.kingpin = k;
m.caster = atan2d(k(:,1), k(:,3));
m.kpi = atan2d(-k(:,2), k(:,3));
g = pose.LBJ + (m.cp(:,3) - pose.LBJ(:,3)) ./ k(:,3) .* k;
m.scrub = m.cp(:,2) - g(:,2);
m.trail = m.cp(:,1) - g(:,1);
[nU, dU] = armPlane(c.upper, pose.UBJ);
[nL, dL] = armPlane(c.lower, pose.LBJ);
one = ones(size(s, 1), 1);
% front view: each arm plane cut in the transverse plane through the
% contact patch - the 3-D instant-axis construction (the upright's instant
% axis is the intersection line of the two arm planes); the suite's
% computeRollCenterFV uses the same construction since 14 Oct 2026
fv = cross([nU(:,2:3), m.cp(:,1) .* nU(:,1) - dU], [nL(:,2:3), m.cp(:,1) .* nL(:,1) - dL], 2);
rcLine = cross([m.cp(:,2:3), one], fv, 2);
rc = cross(rcLine, repmat([1 0 0], numel(one), 1), 2);
m.rcHeight = rc(:,2) ./ rc(:,3) - m.cp(:,3);
% side view (anti-geometry): the arm planes cut in the longitudinal plane
% through the wheel (the suite's computeAntiGeometry: the same since 14 Oct 2026)
sv = cross([nU(:,[1 3]), m.cp(:,2) .* nU(:,2) - dU], [nL(:,[1 3]), m.cp(:,2) .* nL(:,2) - dL], 2);
m.svSlopeCP = (sv(:,2) - m.cp(:,3) .* sv(:,3)) ./ (sv(:,1) - m.cp(:,1) .* sv(:,3));
m.svSlopeWC = (sv(:,2) - pose.WC(:,3) .* sv(:,3)) ./ (sv(:,1) - pose.WC(:,1) .* sv(:,3));
if isfield(pose, 'damperLength'), m.damperLength = pose.damperLength; end
end

function [n, d] = armPlane(arm, bj)
n = cross(repmat(arm.mr - arm.mf, size(bj, 1), 1), bj - arm.mf, 2);
d = sum(n .* arm.mf, 2);
end

function v = unit(v)
v = v ./ vecnorm(v, 2, 2);
end
