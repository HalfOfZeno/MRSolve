function [angleDeg, outboardDeg] = computeHalfShaftAngle(inboardPoint, wheelCenter, spinAxis)
%COMPUTEHALFSHAFTANGLE Working angle of a half-shaft (driveshaft), measured
%   from the pure-lateral (vehicle Y) direction, for one solved pose. 0 deg
%   = shaft running perfectly straight across the car (no CV articulation
%   at all); larger angles mean more CV joint articulation.
%
%   WHY THIS MATTERS: every real CV joint has a maximum rated working
%   angle (beyond it the joint's torque capacity drops and/or it can bind
%   or fail); a suspension geometry that looks perfectly fine kinematically
%   can still be undriveable if it demands more shaft angle at full
%   droop/bump than the joints you can actually buy/fit will tolerate.
%   This is a common thing to discover too late if it isn't checked
%   alongside the kinematics - see main/runDesignAnalysis.m for how this
%   is swept across full travel and compared against vp.cvMaxAngleDeg.
%
%   Only meaningful for a DRIVEN corner (RWD rear, typically) - inboardPoint
%   is the differential/gearbox output (CV joint) location; wheelCenter
%   approximates the outboard CV joint location (a simplification - the
%   true outboard joint is offset slightly inboard of the wheel centre
%   toward the hub, but wheelCenter is close enough for a first-pass check).
%   angleDeg    : INBOARD joint angle - shaft vs. the diff output axis
%                 (vehicle Y).
%   outboardDeg : OUTBOARD joint angle - shaft vs. the wheel spin axis
%                 (pass the pose's spinAxis; NaN if omitted). Added
%                 2026-09-24 (finding S12): the outboard joint also sees
%                 camber and toe change, so both ends must be checked
%                 against the joint rating.
v = wheelCenter(:)' - inboardPoint(:)';
vNorm = v / norm(v);
angleDeg = acosd(min(1, abs(dot(vNorm, [0 1 0]))));
outboardDeg = NaN;
if nargin >= 3 && ~isempty(spinAxis)
    a = spinAxis(:)' / norm(spinAxis);
    outboardDeg = acosd(min(1, abs(dot(vNorm, a))));
end
end
