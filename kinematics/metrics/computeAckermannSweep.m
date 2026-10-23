function results = computeAckermannSweep(hpL, hpR, dL, dR, vp, rackRange)
%COMPUTEACKERMANNSWEEP Sweep rack displacement (mm) and compare the actual
%   left/right steer angles (from the full closed-loop corner solve) to the
%   ideal Ackermann relationship for the given wheelbase/track.
n = numel(rackRange);
steerL = zeros(1, n);
steerR = zeros(1, n);
convL = true(1, n);
convR = true(1, n);
for i = 1:n
    [poseL, flagsL] = solveCornerPose(hpL, dL, 0, rackRange(i));
    [poseR, flagsR] = solveCornerPose(hpR, dR, 0, -rackRange(i));
    convL(i) = flagsL.converged; convR(i) = flagsR.converged;
    % Vehicle-frame steer angles (same sign on both wheels for a common
    % steering input, > 0 = left turn) - see metrics/computeSteerAngle.m.
    steerL(i) = computeSteerAngle(poseL.spinAxis);
    steerR(i) = computeSteerAngle(poseR.spinAxis);
end
results = struct();
results.rack = rackRange;
results.steerLeft = steerL;
results.steerRight = steerR;
results.converged = convL & convR;

% Ideal Ackermann: for the outer-wheel angle actually achieved, what inner
% angle would give a common turn centre on the rear axle line, using the
% configured wheelbase/front track.
% Outer/inner is determined PER POINT from the TURN DIRECTION (the sign of
% the common steer angle), never from which wheel steers more: in a left
% turn (steer > 0) the left wheel is on the inside of the turn, in a right
% turn the left wheel is on the outside. This works for a rack sweep in
% either direction and for ANY geometry - pro-, parallel or anti-Ackermann.
%
% BUG FIX (2026-09-24 solver code review, finding S1): the previous version
% took the wheel with the LARGER steer magnitude as the outer wheel. In a
% pro-Ackermann system the INNER wheel steers more, so that labelled the
% inner wheel "outer" and forced pctAckermann <= 0 for every geometry: the
% shipped hardpoints are about +4% (pro) Ackermann but were reported as
% about -4% (anti). (The 2026-09-21 fix before that had removed a hardcoded
% "right is always outer" assumption, but replaced it with this one.)
steerCommon = steerL + steerR;
isLeftOuter = steerCommon < 0;   % right turn -> left wheel is on the outside
outerDeg = zeros(1, n); innerDeg = zeros(1, n);
outerDeg(isLeftOuter)  = abs(steerL(isLeftOuter));
innerDeg(isLeftOuter)  = abs(steerR(isLeftOuter));
outerDeg(~isLeftOuter) = abs(steerR(~isLeftOuter));
innerDeg(~isLeftOuter) = abs(steerL(~isLeftOuter));
results.isLeftOuter = isLeftOuter;
results.outerDeg = outerDeg;   % magnitude of the OUTSIDE wheel's steer angle
results.innerDeg = innerDeg;   % magnitude of the INSIDE wheel's steer angle

% The wheels steer about their KINGPIN axes, so the ideal-Ackermann
% relation cot(outer) - cot(inner) = t/L uses the spacing of the steering
% pivots -- the kingpin axes' ground intercepts at ride height -- not the
% wheel-centre track (CHANGED 2026-09-24, independent review; with ~47 mm
% scrub radius per side the pivot spacing is ~8% narrower than the track).
results.pivotTrackMm = kingpinGroundY(hpL) + kingpinGroundY(hpR);
tPiv = results.pivotTrackMm;
idealInner = @(outerD) atand( vp.wheelbase ./ max(vp.wheelbase ./ tand(max(outerD, 1e-6)) - tPiv, 1e-6) );
results.idealInnerFromOuter = arrayfun(idealInner, outerDeg);
results.pctAckermann = 100 * (innerDeg - outerDeg) ./ max(results.idealInnerFromOuter - outerDeg, 1e-9);
end

function y = kingpinGroundY(hp)
% |Y| where the ride-height kingpin axis (LBJ -> UBJ) meets the ground
% plane under the tyre (wheel-centre Z minus the static radius)
LBJ = hp.lower.ballJoint0;  UBJ = hp.upper.ballJoint0;
zG = hp.wheel.center0(3) - hp.wheel.staticRadius;
t = (zG - LBJ(3)) / (UBJ(3) - LBJ(3));
y = abs(LBJ(2) + t * (UBJ(2) - LBJ(2)));
end
