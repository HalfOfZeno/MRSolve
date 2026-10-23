function R = rodriguesMatrix(axisDir, thetaDeg)
%RODRIGUESMATRIX Rotation matrix for a rotation of thetaDeg about the unit
%   vector axisDir (Rodrigues' rotation formula). General 3-D axis, not
%   restricted to any coordinate direction.
a = axisDir(:) / norm(axisDir(:));
th = deg2rad(thetaDeg);
K = [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
R = eye(3) + sin(th)*K + (1 - cos(th))*(K*K);
end
