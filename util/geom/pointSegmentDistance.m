function d = pointSegmentDistance(P, a, b)
%POINTSEGMENTDISTANCE Distance from points to the segment a-b (MRSolve util, 15 Nov 2026).
%   d = pointSegmentDistance(P, a, b)   P N x 3 (or 1 x 3), a / b 1 x 3; d N x 1
% Projection parameter t = (P - a).(b - a) / |b - a|^2 clamped to [0, 1]; the denominator is floored at eps so a
% degenerate segment (a = b) returns the point-to-point distance instead of NaN (the former copy in
% exportSkeletonCSV.m had no floor). Replaces three local copies (cad/exportSkeletonCSV, cad/frameTabCheck,
% opt/ranked/evaluateActuationR), which differed only in argument order and in that guard.
ab = b - a;
t = min(max(((P - a) * ab.') / max(ab * ab.', eps), 0), 1);
d = sqrt(sum((P - (a + t .* ab)).^2, 2));
end
