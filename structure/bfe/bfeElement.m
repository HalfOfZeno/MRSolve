function [kg, kl, T, L] = bfeElement(xa, xb, A, I, J, E, G)
%BFEELEMENT One straight, prismatic 3-D beam (Euler-Bernoulli, 2 nodes x 6 DOF).
%   [kg, kl, T, L] = bfeElement(xa, xb, A, I, J, E, G)
%   xa, xb  end points (mm, 1x3);  A (mm^2), I (mm^4, same about both section axes: round tube), J (mm^4)
%   E, G    N/mm^2
%   kg      12x12 stiffness in GLOBAL axes (N/mm, N, N mm)  = T' * kl * T
%   kl      12x12 stiffness in LOCAL axes (x along the member)
%   T       12x12 rotation (global -> local), L length
% DOF order per node: ux uy uz rx ry rz; node a = 1..6, node b = 7..12.
%
% STEP 1 - local axes. x runs a -> b. y and z only have to be perpendicular to x and to each other: a round tube has
% the same I about every diameter, so ANY choice gives the same kg (this is why a reference-vector trick is enough).
L = norm(xb - xa); ex = (xb - xa) / L;
ref = [0 0 1]; if abs(dot(ex, ref)) > 0.9, ref = [0 1 0]; end
ey = cross(ref, ex); ey = ey / norm(ey); ez = cross(ex, ey);
lam = [ex; ey; ez]; T = blkdiag(lam, lam, lam, lam);
% STEP 2 - the four uncoupled actions of a straight beam (they don't interact in local axes, which is what lets us split
% the strain energy into axial / bending / torsion exactly later):
kl = zeros(12);
kl([1 7], [1 7])   = E * A / L * [1 -1; -1 1];        % axial: a bar, EA/L
kl([4 10], [4 10]) = G * J / L * [1 -1; -1 1];        % twist about its own axis, GJ/L
% bending: the slope-deflection (cubic Hermite) terms. 12EI/L^3 = force per unit sideways shift with the ends kept
% square; 6EI/L^2 couples shift and end rotation; 4EI/L / 2EI/L = moment per unit end rotation at the near / far end.
b = E * I / L^3 * [12, 6*L, -12, 6*L; 6*L, 4*L^2, -6*L, 2*L^2; -12, -6*L, 12, -6*L; 6*L, 2*L^2, -6*L, 4*L^2];
kl([2 6 8 12], [2 6 8 12]) = b;                       % sideways v (local y) with rotation rz
s = [1 -1 1 -1; -1 1 -1 1; 1 -1 1 -1; -1 1 -1 1];    % w (local z) pairs with -ry (right-hand rule), so the coupling
kl([3 5 9 11], [3 5 9 11]) = b .* s;                  % terms flip sign
% STEP 3 - rotate to global axes
kg = T' * kl * T;
end
