function [pt, parallelFlag] = lineIntersect2D(p1, d1, p2, d2, tol)
%LINEINTERSECT2D Intersection point of two 2-D lines, each given as a point
%   plus a direction vector. parallelFlag = true (pt = [NaN NaN]) when the
%   lines are parallel/near-parallel (a geometric singularity for whatever
%   construction called this, e.g. roll-centre at infinity).
if nargin < 5
    tol = 1e-9;
end
p1 = p1(:)'; d1 = d1(:)';
p2 = p2(:)'; d2 = d2(:)';
A = [d1(1) -d2(1); d1(2) -d2(2)];
detA = A(1,1)*A(2,2) - A(1,2)*A(2,1);
if abs(detA) < tol
    pt = [NaN NaN];
    parallelFlag = true;
    return;
end
b = (p2 - p1)';
t = A \ b;
pt = p1 + t(1)*d1;
parallelFlag = false;
end
