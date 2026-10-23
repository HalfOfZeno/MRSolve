function p = rotatePointAboutAxis(p0, axisPoint, axisDir, thetaDeg)
%ROTATEPOINTABOUTAXIS Rotate point p0 by thetaDeg about the 3-D line
%   axisPoint + t*axisDir. This is the fundamental "wishbone as a rigid arm
%   rotating about a fixed chassis axis" primitive used throughout the
%   solver.
p0 = p0(:)';
axisPoint = axisPoint(:)';
R = rodriguesMatrix(axisDir, thetaDeg);
p = axisPoint + (R * (p0 - axisPoint)')';
end
