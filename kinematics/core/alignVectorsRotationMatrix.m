function R = alignVectorsRotationMatrix(u, v)
%ALIGNVECTORSROTATIONMATRIX Minimal rotation matrix mapping unit vector u
%   onto unit vector v (used to re-orient the upright body when the kingpin
%   axis direction changes between reference and current pose).
u = u(:) / norm(u(:));
v = v(:) / norm(v(:));
c = dot(u, v);
axisVec = cross(u, v);
s = norm(axisVec);
if s < 1e-9
    if c > 0
        R = eye(3);
    else
        tmp = [1;0;0];
        if abs(u(1)) > 0.9
            tmp = [0;1;0];
        end
        ax = cross(u, tmp);
        ax = ax / norm(ax);
        R = rodriguesMatrix(ax, 180);
    end
else
    axisVec = axisVec / s;
    angleDeg = atan2d(s, c);
    R = rodriguesMatrix(axisVec, angleDeg);
end
end
