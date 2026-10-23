function [motionRatio, installRatio] = computeMotionRatios(wheelTravel, damperLength)
%COMPUTEMOTIONRATIOS Damper motion ratio (d(damper length)/d(wheel travel))
%   via a central-difference gradient across the sweep, and the associated
%   wheel-rate installation ratio (installRatio = motionRatio^2, i.e. wheel
%   rate = spring rate * motionRatio^2 - verify this matches your team's
%   naming convention, it varies between FSAE teams).
%
%   SIGN: motionRatio is SIGNED -- wheel travel is positive in bump, so a
%   working coil-over (a compression element) gives motionRatio < 0. The
%   square in installRatio hides the sign, so it is checked explicitly by
%   metrics/checkFSAERulesCompliance.m (V.3.1.1 operational suspension).
%
%   NaN-SAFE (fixed in the 2026-09-21 code review): a non-converged sweep
%   step's wheelTravel/damperLength is already NaN (see
%   core/runCornerSweep.m), and must not "leak" into the motion ratio of
%   its NEIGHBOURING, otherwise-perfectly-valid steps. Calling MATLAB's
%   gradient() directly on data containing NaNs does exactly that - it
%   uses a central difference against BOTH neighbours at every interior
%   point, so one non-converged neighbour poisons the ratio at an
%   otherwise-good point too, silently discarding one extra valid data
%   point at every boundary of a non-converged region (visible as an extra
%   gap in viz/plotSweepMetrics.m's motion-ratio subplot). Instead, build
%   the difference from whichever neighbour(s) are actually valid at each
%   point, falling back to a one-sided difference at a boundary and to NaN
%   only when NO valid neighbour exists at all. This is numerically
%   IDENTICAL to gradient() everywhere fully converged (matches its own
%   central/one-sided choice at interior points/array ends respectively) -
%   it only changes the result at points adjacent to a non-converged step.
n = numel(wheelTravel);
motionRatio = nan(size(damperLength));
valid = ~isnan(wheelTravel) & ~isnan(damperLength);
for i = 1:n
    if ~valid(i)
        continue;
    end
    hasPrev = i > 1 && valid(i-1);
    hasNext = i < n && valid(i+1);
    if hasPrev && hasNext
        motionRatio(i) = (damperLength(i+1) - damperLength(i-1)) / (wheelTravel(i+1) - wheelTravel(i-1));
    elseif hasNext
        motionRatio(i) = (damperLength(i+1) - damperLength(i)) / (wheelTravel(i+1) - wheelTravel(i));
    elseif hasPrev
        motionRatio(i) = (damperLength(i) - damperLength(i-1)) / (wheelTravel(i) - wheelTravel(i-1));
    end
    % else: an isolated valid point with no valid neighbour on either side
    % has no well-defined local slope - leave it as NaN.
end
installRatio = motionRatio .^ 2;
end
