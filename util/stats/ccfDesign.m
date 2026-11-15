function Z = ccfDesign(k)
%CCFDESIGN Face-centred central composite design in coded units: 2^k corners, 2k face centres, the centre (15 Nov 2026).
%   Z = ccfDesign(k)    n x k, entries -1 / 0 / +1, duplicates removed (k = 1: 3 points, 2: 9, 3: 15)
% Face-centred (alpha = 1) keeps every point inside the factor ranges - a CFD factor above 1.00 or a driver skill above
% 1.00 is not a physical car - and still separates the curvature terms of a quadratic.
C = dec2bin(0:2^k - 1, k) - '0'; C = 2 * C - 1;
F = [eye(k); -eye(k)];
Z = unique([C; F; zeros(1, k)], 'rows', 'stable');
Z = sortrows(Z, k:-1:1);
end
