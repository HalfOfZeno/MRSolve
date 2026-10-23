function [d, g] = evaluateActuationR(c, rp)
%EVALUATEACTUATIONR Pushrod-rocker-damper metrics and constraints (g <= 0)
% of a ranked corner. Motion ratio = damper compression per unit wheel bump.
z = (rp.travelDesign(1):2.5:rp.travelDesign(2)).';
pose = solveTravelR(c, z, 0);
L = pose.damperLength;
mr = -gradient(L, z);
i0 = find(z == 0, 1);
iEnd = [find(z == -25, 1), find(z == 25, 1)];
rideLength = rp.damperLengthExtended - rp.damperRideFraction * rp.damperStroke;
droop = travelAt(flipud(L(1:i0)), flipud(z(1:i0)), rp.damperLengthExtended);
bump = travelAt(L(i0:end), z(i0:end), rp.damperLengthExtended - rp.damperStroke);
d.motionRatio = mr(i0);
d.progression = mr(iEnd(2)) / mr(iEnd(1));
d.usableTravel = bump - droop;
d.droop = -droop;
d.bump = bump;
d.rockerSweep = rad2deg(angleBetween(pose.RD(1,:) - c.rocker.p1, pose.RD(end,:) - c.rocker.p1));
u = (c.rocker.p2 - c.rocker.p1) / norm(c.rocker.p2 - c.rocker.p1);
lever = @(p) norm((p - c.rocker.p1) - ((p - c.rocker.p1) * u.') * u);
pushAngle = asind(abs(unit(c.rocker.pushrod - c.pushrod.outer) * [0 0 1].'));
clearArm = min(segmentDistance(pose.PO, pose.RP, pose.UBJ, c.upper.mf, c.upper.mr));
d.tyreClearance = tyreClearanceR(c, pose, {pose.PO, pose.RP});
n = cross(c.lower.mr - c.lower.mf, c.lower.bj - c.lower.mf);
armOffset = abs((c.pushrod.outer - c.lower.mf) * n.') / norm(n);
inside = [c.rocker.p1; c.rocker.p2; c.rocker.pushrod; c.rocker.damper; c.damper.chassis];
g = [sum(~pose.valid)
     abs(L(i0) - rideLength) - 0.5
     rp.minUsableTravel - d.usableTravel
     20 - d.droop
     25 - d.bump
     1 - d.progression
     d.progression - 1.15
     30 - [lever(c.rocker.pushrod); lever(c.rocker.damper)]
     norm(c.rocker.p2 - c.rocker.p1) - 60
     30 - norm(c.rocker.p2 - c.rocker.p1)
     d.rockerSweep - 70
     25 - pushAngle
     10 - clearArm
     rp.tyreClearance - d.tyreClearance
     armOffset - 30
     cockpitIntrusionR(inside, rp)];
end

function z = travelAt(L, zs, level)
n = find(~isfinite(L), 1) - 1;
if isempty(n), n = numel(L); end
k = find(sign(L(2:n) - level) ~= sign(L(1) - level), 1);
if n < 2
    z = NaN;
elseif isempty(k)
    z = zs(n);
else
    z = zs(k) + (level - L(k)) * (zs(k+1) - zs(k)) / (L(k+1) - L(k));
end
end

function a = angleBetween(u, v)
a = atan2(norm(cross(u, v)), dot(u, v));
end

function v = unit(v)
v = v / norm(v);
end

function d = segmentDistance(a0, a1, bjs, m1, m2)
d = min(segSeg(a0, a1, bjs, repmat(m1, size(bjs, 1), 1)), segSeg(a0, a1, bjs, repmat(m2, size(bjs, 1), 1)));
end

function d = segSeg(p1, q1, p2, q2)
t = reshape(linspace(0, 1, 21), 1, 1, []);
A = p1 + (q1 - p1) .* t;
B = p2 + (q2 - p2) .* permute(t, [1 2 4 3]);
d = min(vecnorm(A - B, 2, 2), [], [3 4]);
end
