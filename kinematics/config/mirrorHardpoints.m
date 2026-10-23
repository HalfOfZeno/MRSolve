function hpR = mirrorHardpoints(hpL)
%MIRRORHARDPOINTS Mirror a left-side corner's hardpoints to the right side
%   (negate Y). ASSUMED-5: left-right vehicle symmetry - equations.txt gives
%   only one side. If your car is asymmetric, define the right side directly
%   instead of using this function.
hpR = hpL;
hpR.side = 'R';

hpR.upper.ballJoint0 = mirrorY(hpL.upper.ballJoint0);
hpR.upper.axisPoint  = mirrorY(hpL.upper.axisPoint);
hpR.upper.axisDir    = mirrorY(hpL.upper.axisDir);

hpR.lower.ballJoint0 = mirrorY(hpL.lower.ballJoint0);
hpR.lower.axisPoint  = mirrorY(hpL.lower.axisPoint);
hpR.lower.axisDir    = mirrorY(hpL.lower.axisDir);

hpR.tie.outer0      = mirrorY(hpL.tie.outer0);
hpR.tie.inner0      = mirrorY(hpL.tie.inner0);
hpR.tie.rackAxisDir = mirrorY(hpL.tie.rackAxisDir);

hpR.wheel.center0 = mirrorY(hpL.wheel.center0);

if isfield(hpL, 'pushrod')
    hpR.pushrod.inboardOnArm = mirrorY(hpL.pushrod.inboardOnArm);
end
if isfield(hpL, 'bellcrank')
    hpR.bellcrank.pivot            = mirrorY(hpL.bellcrank.pivot);
    hpR.bellcrank.axisDir          = mirrorY(hpL.bellcrank.axisDir);
    hpR.bellcrank.pushrodArmPoint0 = mirrorY(hpL.bellcrank.pushrodArmPoint0);
    hpR.bellcrank.damperArmPoint0  = mirrorY(hpL.bellcrank.damperArmPoint0);
end
if isfield(hpL, 'damper')
    hpR.damper.chassisPoint = mirrorY(hpL.damper.chassisPoint);
end
% (added 2026-09-24) optional real leg pivots, and the diff output point:
% it used to stay on the LEFT for the mirrored right corner, so the right
% half-shaft angle was computed to the wrong side of the diff
for arm = {'upper', 'lower'}
    if isfield(hpL.(arm{1}), 'legPoints') && ~isempty(hpL.(arm{1}).legPoints)
        hpR.(arm{1}).legPoints = mirrorY(hpL.(arm{1}).legPoints);
    end
end
if isfield(hpL, 'driveshaft') && isfield(hpL.driveshaft, 'inboardPoint')
    hpR.driveshaft.inboardPoint = mirrorY(hpL.driveshaft.inboardPoint);
end
end

function p = mirrorY(p)
p(:, 2) = -p(:, 2);     % works for a point, a direction, or an N x 3 list
end
