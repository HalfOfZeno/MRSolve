function [rcHeight, rcY, degenerate] = computeRollCenterPaired(hpL, poseL, hpR, poseR)
%COMPUTEROLLCENTERPAIRED True two-sided front-view roll-centre construction.
%
%   WHY THIS EXISTS (vs. computeRollCenterFV.m): the single-corner version
%   finds ONE side's instant centre and intersects the contact-patch line
%   with the vehicle centreline (Y=0), which is only exactly correct if the
%   car is perfectly symmetric AND both wheels are at the SAME bump/droop
%   state. During actual body roll the two wheels are at DIFFERENT states
%   (one in bump, one in droop), so their instant centres are generally not
%   mirror images of each other and the classical two-line construction -
%   line from each wheel's contact patch through that wheel's own instant
%   centre, intersect the two lines - is the correct one. That is what this
%   function does. Feed it poses from a matched pair produced by
%   core/runRollSweep.m (NOT two independent single-corner sweeps).
%
%   Inputs: hpL/poseL and hpR/poseR are the (hardpoints, solved pose) for
%   the left and right corners of ONE axle at the SAME roll-sweep step.
%
%   Returns rcHeight (mm, Z of the roll centre), rcY (mm, its Y position -
%   should be very close to 0 for a symmetric car; a large nonzero value is
%   a useful diagnostic that something asymmetric is happening), and
%   degenerate (true if either side's instant centre construction failed,
%   e.g. an over-articulated pose, or the two contact-patch lines are
%   parallel).
viewDims = [2 3];   % Y, Z (front view)

icL = cornerInstantCentre(hpL, poseL, viewDims);
icR = cornerInstantCentre(hpR, poseR, viewDims);

if any(isnan(icL)) || any(isnan(icR))
    rcHeight = NaN; rcY = NaN; degenerate = true;
    return;
end

% Contact patches sit at wheelCentre_z - tyre radius in the chassis frame,
% so in roll the ground LINE through them is tilted relative to the chassis.
% (FIX 2026-09-24, solver code review finding S4: both were pinned at
% chassis Z = 0, which is the ground only at ride height.)
contactL = [poseL.wheelCenter(2), poseL.wheelCenter(3) - hpL.wheel.staticRadius];
contactR = [poseR.wheelCenter(2), poseR.wheelCenter(3) - hpR.wheel.staticRadius];

[rcPt, parallelFlag] = lineIntersect2D(contactL, icL - contactL, contactR, icR - contactR);
if parallelFlag
    rcHeight = NaN; rcY = NaN; degenerate = true;
else
    rcY = rcPt(1);
    % height ABOVE THE GROUND LINE (perpendicular distance, + = above)
    g = contactR - contactL;
    nUp = [-g(2), g(1)] / norm(g);
    if nUp(2) < 0, nUp = -nUp; end
    rcHeight = dot(rcPt - contactL, nUp);
    degenerate = false;
end
end

function icPt = cornerInstantCentre(hp, pose, viewDims)
% 14 Oct 2026: the arm planes cut in the transverse plane through this
% wheel's contact patch (the instant-axis construction, swingArmLine2D)
station = [pose.wheelCenter(1), pose.wheelCenter(2), pose.wheelCenter(3) - hp.wheel.staticRadius];
[pU, dU, degU] = swingArmLine2D(hp.upper.axisPoint, hp.upper.axisDir, pose.UBJ, viewDims, station);
[pL, dL, degL] = swingArmLine2D(hp.lower.axisPoint, hp.lower.axisDir, pose.LBJ, viewDims, station);
if degU || degL
    icPt = [NaN NaN];
    return;
end
[icPt, parFlag] = lineIntersect2D(pU, dU, pL, dL);
if parFlag
    icPt = [NaN NaN];
end
end
