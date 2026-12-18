function hp = cornerToHp(c, hpTemplate)
%CORNERTOHP The ranked optimizer's corner struct -> the suite's hardpoint
% struct, on top of a template (keeps side, corner, compliance, wheel
% fields): wishbone axis from the two mounts (axisPoint = their midpoint,
% axisDir = unit(rear - front), legSpread = their distance, legPoints = the
% mounts), tie rod, pushrod on the lower arm, bellcrank pivot = the rocker
% axis midpoint with its direction, damper chassis point.
hp = hpTemplate;
hp.upper = armOut(hp.upper, c.upper);
hp.lower = armOut(hp.lower, c.lower);
hp.tie.outer0 = c.tie.outer(:)'; hp.tie.inner0 = c.tie.inner(:)';
hp.tie.rackAxisDir = [0 1 0];
hp.wheel.center0 = c.wheel.center(:)';
if isfield(c, 'rocker')
    hp.pushrod = struct('attachedTo', getfield_or(c.pushrod, 'arm', 'lower'), 'inboardOnArm', c.pushrod.outer(:)');   % 17 Nov: pullrod keeps 'upper'
    u = (c.rocker.p2 - c.rocker.p1) / norm(c.rocker.p2 - c.rocker.p1);
    hp.bellcrank = struct('pivot', 0.5 * (c.rocker.p1 + c.rocker.p2), 'axisDir', u, ...
        'pushrodArmPoint0', c.rocker.pushrod(:)', 'damperArmPoint0', c.rocker.damper(:)');
hp.bellcrank.halfSpan = norm(c.rocker.p2 - c.rocker.p1) / 2;   % 17 Nov 2026: keep the bearing span (hpToCorner read 20 mm)
    hp.damper = struct('chassisPoint', c.damper.chassis(:)');
end
end
function w = armOut(w, a)
% axisPoint = the MIDPOINT of the two mounts, so the CAD export's
% axisPoint -+ legSpread/2 * axisDir (cad/hardpointsToXlsx.m) reproduces
% the mounts exactly; legPoints carry them for the drawing and the apex angle
w.ballJoint0 = a.bj(:)';
d = a.mr - a.mf; L = norm(d);
w.axisPoint = 0.5 * (a.mf(:)' + a.mr(:)'); w.axisDir = d / L; w.legSpread = L; w.legPoints = [a.mf(:)'; a.mr(:)'];
end

