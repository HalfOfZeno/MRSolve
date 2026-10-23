function hp = applyFreeVariablesAntiGeo(hpBase, fieldPaths, x)
%APPLYFREEVARIABLESANTIGEO Inverse of config/hardpointFreeVariablesAntiGeo.m:
%   applies the ordinary point-based fields via core/applyFreeVariables.m
%   (all but the last 2 entries of x), then rotates hpBase's CURRENT
%   hp.upper.axisDir / hp.lower.axisDir about world Y by the two trailing
%   tilt angles (degrees) in x. Rotating the CURRENT axisDir (not a fixed
%   original baseline) makes tilts compose correctly across the warm-start
%   refinement pattern this project uses (main/fastCornerOptimize.m
%   re-seeded from its own previous result call after call).
nPts = numel(fieldPaths) * 3;
hp = applyFreeVariables(hpBase, fieldPaths, x(1:nPts));
tiltUpperDeg = x(nPts+1);
tiltLowerDeg = x(nPts+2);
hp.upper.axisDir = rotateDirY(hp.upper.axisDir, tiltUpperDeg);
hp.lower.axisDir = rotateDirY(hp.lower.axisDir, tiltLowerDeg);
end

function dOut = rotateDirY(dIn, tiltDeg)
theta = deg2rad(tiltDeg);
Ry = [cos(theta) 0 sin(theta); 0 1 0; -sin(theta) 0 cos(theta)];
dOut = (Ry * dIn(:))';
n = norm(dOut);
if n > 1e-9
    dOut = dOut / n;
else
    dOut = dIn;
end
end
