function [rcHeight, icYZ, degenerate] = computeRollCenterFV(hp, pose)
%COMPUTEROLLCENTERFV Front-view roll centre height using the classical
%   instant-centre construction, implemented via the swing-arm lines of
%   swingArmLine2D (since 14 Oct 2026 the arm planes' traces in the
%   transverse plane through the contact patch - the 3-D instant-axis
%   construction, exact for inclined wishbone axes too): intersect the
%   upper- and lower-wishbone lines to get the corner's instant centre,
%   then intersect the line from the contact patch through that instant
%   centre with the vehicle centreline (Y=0).
%
%   rcHeight is measured from the GROUND, which in the chassis frame sits
%   at wheelCentre_z - tyre radius for this (heave) pose - i.e. the ground
%   moves with wheel travel. At ride height that is Z = 0, so ride-height
%   numbers are unchanged.
%
%   FIX (2026-09-24, solver code review finding S4): the contact patch used
%   to be pinned at chassis Z = 0 for every pose, which is only the ground
%   at ride height; at +-30 mm travel that mis-stated roll-centre height by
%   about 12-14 mm.
viewDims = [2 3];   % Y, Z (front view)
% 14 Oct 2026: the arm planes are cut in the transverse plane through the
% contact patch (the rigorous instant-axis construction, see
% swingArmLine2D's `station` argument); identical to the former
% projected-velocity line for X-parallel axes, 1-2 mm on the tilted v6 front
zGround = pose.wheelCenter(3) - hp.wheel.staticRadius;
station = [pose.wheelCenter(1), pose.wheelCenter(2), zGround];
[pU, dU, degU] = swingArmLine2D(hp.upper.axisPoint, hp.upper.axisDir, pose.UBJ, viewDims, station);
[pL, dL, degL] = swingArmLine2D(hp.lower.axisPoint, hp.lower.axisDir, pose.LBJ, viewDims, station);
[icYZ, parallelFlag] = lineIntersect2D(pU, dU, pL, dL);
degenerate = degU || degL || parallelFlag;
if degenerate
    rcHeight = NaN;
    return;
end
contactYZ = [pose.wheelCenter(2), zGround];
[rcPt, par2] = lineIntersect2D(contactYZ, icYZ - contactYZ, [0 0], [0 1]);
if par2
    rcHeight = NaN;
    degenerate = true;
else
    rcHeight = rcPt(2) - zGround;
end
end
