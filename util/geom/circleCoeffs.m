function [A, B, C] = circleCoeffs(d, r, e1, e2, len2, mode)
%CIRCLECOEFFS Coefficients of a point on a circle at a fixed distance from a point (MRSolve util, 15 Nov 2026).
% A point on the circle  c + r (cos a e1 + sin a e2)  lies at distance sqrt(len2) from p, with d = c - p, when
%   |d + r (cos a e1 + sin a e2)|^2 = len2   <=>   A cos a + B sin a = C,
%   A = 2 r d.e1,  B = 2 r d.e2,  C = len2 - |d|^2 - r^2          (e1 _|_ e2, both unit)
% The closed-form wishbone / bell-crank solves (solveCornerPose, solveBellcrank, solveCornerR) all reduce a link
% length constraint to this; one copy replaces the three that were local functions.
%   [A, B, C] = circleCoeffs(d, r, e1, e2, len2)          d a single 3-vector (any orientation): dot products
%   [A, B, C] = circleCoeffs(d, r, e1, e2, len2, 'rows')  d is N x 3 (one candidate per row), e1 / e2 1 x 3: N x 1
% The two forms are the exact expressions of the former local copies (dot vs matrix product), so results are
% bit-identical at every call site.
if nargin >= 6 && strcmp(mode, 'rows')
    A = 2 * r * (d * e1.');
    B = 2 * r * (d * e2.');
    C = len2 - sum(d.^2, 2) - r^2;
else
    A = 2 * r * dot(d, e1);
    B = 2 * r * dot(d, e2);
    C = len2 - dot(d, d) - r^2;
end
end
