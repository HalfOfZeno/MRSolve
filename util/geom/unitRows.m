function v = unitRows(v)
%UNITROWS Normalise each row of v to unit length (MRSolve util, 15 Nov 2026): v ./ vecnorm(v, 2, 2).
% Replaces the identical local 'unit' copies in opt/ranked/cornerMetricsR.m and solveCornerR.m.
v = v ./ vecnorm(v, 2, 2);
end
