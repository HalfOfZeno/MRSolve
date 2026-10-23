function branch = circleBranch(A, B, C)
%CIRCLEBRANCH The branch (+1 / -1) of circleAngle that returns the angle
%   nearest zero at the reference pose, so a sweep stays on the assembled
%   linkage's own branch (never the flipped / folded root).
a = abs([circleAngle(A, B, C, 1), circleAngle(A, B, C, -1)]);
branch = 1 - 2 * (a(2) < a(1));
end
