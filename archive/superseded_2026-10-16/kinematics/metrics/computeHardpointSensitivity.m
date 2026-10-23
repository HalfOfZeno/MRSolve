function tbl = computeHardpointSensitivity(hp, thetaLVec, rackDisp, deltaMm)
%COMPUTEHARDPOINTSENSITIVITY Finite-difference sensitivity of three key
%   design metrics - bump-steer gain, camber gain, and ride-height roll-
%   centre height - to every X/Y/Z coordinate of the six real (CAD-sourced,
%   not placeholder) hardpoints: upper ball joint, upper wishbone inboard
%   axis point, lower ball joint, lower wishbone inboard axis point, and
%   the tie-rod's outer and inner points.
%
%   WHY THIS MATTERS: it answers "which hardpoint should I actually spend
%   manufacturing precision on?" A hardpoint with a large sensitivity means
%   a small build/assembly error there noticeably changes the car's
%   behaviour; a hardpoint with a tiny sensitivity can be built more
%   loosely without consequence. This is exactly the kind of question a
%   tolerance stack-up or GD&T decision should be based on, and it is
%   otherwise very hard to build intuition for by hand.
%
%   Method: central finite difference. For every (point, axis) pair, solve
%   a short sweep with that ONE coordinate nudged +deltaMm and again
%   -deltaMm (everything else held fixed), extract each metric from both,
%   and divide the difference by 2*deltaMm. deltaMm should be small enough
%   to stay in the locally-linear regime (1mm is a reasonable default -
%   see main/runDesignAnalysis.m) but not so small that floating-point
%   noise in the solver's own convergence tolerance dominates the result.
%
%   Returns tbl, a struct array (one row per point/axis pair) with fields
%   point, axis, dBumpSteerGain, dCamberGain, dRCHeight - sort by
%   abs(dBumpSteerGain) etc. to rank hardpoints by influence on that metric.
pointFields = {'upper.ballJoint0', 'upper.axisPoint', 'lower.ballJoint0', ...
    'lower.axisPoint', 'tie.outer0', 'tie.inner0'};
axisNames = {'X', 'Y', 'Z'};

rows = struct('point', {}, 'axis', {}, 'dBumpSteerGain', {}, 'dCamberGain', {}, 'dRCHeight', {});
for f = 1:numel(pointFields)
    for a = 1:3
        hpPlus  = perturbHardpointField(hp, pointFields{f}, a,  deltaMm);
        hpMinus = perturbHardpointField(hp, pointFields{f}, a, -deltaMm);
        sPlus  = summarizeCorner(hpPlus,  thetaLVec, rackDisp);
        sMinus = summarizeCorner(hpMinus, thetaLVec, rackDisp);

        row.point = pointFields{f};
        row.axis = axisNames{a};
        row.dBumpSteerGain = (sPlus.bumpSteerGain - sMinus.bumpSteerGain) / (2*deltaMm);
        row.dCamberGain    = (sPlus.camberGain    - sMinus.camberGain)    / (2*deltaMm);
        row.dRCHeight      = (sPlus.rcHeightRide  - sMinus.rcHeightRide)  / (2*deltaMm);
        rows(end+1) = row; %#ok<AGROW>
    end
end
tbl = rows;
end

function s = summarizeCorner(hp, thetaLVec, rackDisp)
% toe/camber/roll-centre only: drop the actuation (pushrod/bellcrank/damper)
% so the sweep does not solve the bellcrank loop 36x for nothing, and a
% bellcrank lock-out cannot discard valid corner poses (2026-09-24, review)
hp = rmfield(hp, intersect({'pushrod', 'bellcrank', 'damper'}, fieldnames(hp)));
d = deriveCornerGeometry(hp);
sweep = runCornerSweep(hp, d, thetaLVec, rackDisp);
ok = sweep.converged & ~isnan(sweep.wheelTravel);
travel = sweep.wheelTravel(ok);
toe = sweep.toeDeg(ok);
camber = sweep.camberDeg(ok);
if numel(travel) >= 2
    s.bumpSteerGain = (toe(end) - toe(1)) / (travel(end) - travel(1));
    s.camberGain = (camber(end) - camber(1)) / (travel(end) - travel(1));
else
    s.bumpSteerGain = NaN;
    s.camberGain = NaN;
end
[~, iMid] = min(abs(sweep.thetaL));
s.rcHeightRide = sweep.rcHeight(iMid);
end
