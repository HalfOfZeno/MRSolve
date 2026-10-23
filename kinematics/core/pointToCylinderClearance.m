function clearance = pointToCylinderClearance(pt, cylCenter, cylAxis, outerRadius, halfLength, innerRadius)
%POINTTOCYLINDERCLEARANCE Signed clearance from a point to the surface of a
%   finite ANNULAR cylinder (a tube): outerRadius is the tyre's outer
%   (rolling) radius, innerRadius (default 0) excludes a central hub region
%   - anything radially inside innerRadius is normal upright/hub/brake
%   territory and is NOT flagged, no matter its axial position, because a
%   real wheel assembly legitimately has hardware living in there. Only the
%   material annulus between innerRadius and outerRadius (i.e. the actual
%   tyre/rim cross-section) counts as a possible interference region.
%
%   NEGATIVE return = inside the tyre annulus (a modelled interference);
%   +Inf = radially within the excluded hub region (not a concern here);
%   otherwise, the (non-negative) clearance to the annulus's nearest
%   surface. See computePackagingClearance.m for how this is used, and why
%   this is a first-pass screen (zero-thickness link lines), not a CAD
%   collision detector.
if nargin < 6
    innerRadius = 0;
end
rel = pt(:)' - cylCenter(:)';
axisU = cylAxis(:)' / norm(cylAxis(:)');
a = dot(rel, axisU);
radialVec = rel - a * axisU;
radialDist = norm(radialVec);

if radialDist < innerRadius
    clearance = Inf;   % hub-exclusion zone - not a tyre-interference concern
    return;
end

if abs(a) <= halfLength
    % Within the tyre's axial (width) extent - clearance to the outer
    % tread surface (negative = inside the tyre).
    clearance = radialDist - outerRadius;
else
    % Beyond the tyre's width - clearance to the nearest sidewall/edge.
    axialOverhang = abs(a) - halfLength;
    radialOverhang = max(radialDist - outerRadius, 0);
    clearance = hypot(axialOverhang, radialOverhang);
    if radialDist <= outerRadius
        clearance = axialOverhang;   % directly above/below the sidewall
    end
end
end
