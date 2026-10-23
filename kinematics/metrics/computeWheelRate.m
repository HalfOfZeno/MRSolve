function wheelRate = computeWheelRate(springRate, installRatio)
%COMPUTEWHEELRATE Wheel rate (N/mm) = spring rate (N/mm, measured along the
%   damper/spring axis) * installRatio (dimensionless, = motionRatio^2;
%   see computeMotionRatios.m). Vectorised - pass the whole sweep's
%   installRatio curve to get wheel rate vs travel in one call, since a
%   non-linear pushrod/bellcrank installation ratio means wheel rate is
%   NOT constant across travel even with a linear coil spring - this is
%   often a deliberate design choice (e.g. a rising-rate install to add
%   roll/pitch resistance only late in travel without a stiffer spring).
wheelRate = springRate .* installRatio;
end
