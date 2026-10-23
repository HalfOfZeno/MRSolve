function ang = circleAngle(A, B, C, branch)
%CIRCLEANGLE Solve A*cos(a) + B*sin(a) = C for a (rad) on the given branch
%   (+1 / -1): the loop-closure equation of a point on a circle (radius r
%   about an axis) that must sit at a fixed distance from another point. NaN
%   where |C| > hypot(A, B): no solution, the linkage locks out. Vectorised.
%   (Closed-form kinematics from the rebuilt FSAE_Suspension_Sim, 29 Sep
%   2026, adopted by the suite on 8 Oct 2026.)
R = hypot(A, B);
ang = atan2(B, A) + branch .* acos(C ./ R);
ang(abs(C) > R) = NaN;
ang = mod(ang + pi, 2*pi) - pi;
end
