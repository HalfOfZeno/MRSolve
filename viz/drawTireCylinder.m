function h = drawTireCylinder(ax, center, axisDir, radius, halfWidth, faceColor, faceAlpha)
%DRAWTIRECYLINDER Shaded 3-D cylinder approximating the tyre's swept
%   envelope (same geometric model used by the packaging-clearance check,
%   metrics/computePackagingClearance.m - the picture and the numeric
%   safety check agree with each other by construction). axisDir need not
%   be normalised. Reuses core/alignVectorsRotationMatrix.m (the same
%   rotation utility the solver itself uses) to orient a unit cylinder
%   built along +Z onto the wheel's actual spin axis, rather than hand-
%   rolling a second copy of that math here.
if nargin < 7
    faceAlpha = 1;
end
n = 28;
[Xc, Yc, Zc] = cylinder(radius, n);
Zc = (Zc - 0.5) * 2 * halfWidth;   % re-centre unit cylinder to [-halfWidth, +halfWidth]

Rm = alignVectorsRotationMatrix([0 0 1], axisDir);
pts = Rm * [Xc(:)'; Yc(:)'; Zc(:)'];
Xr = reshape(pts(1,:), size(Xc)) + center(1);
Yr = reshape(pts(2,:), size(Yc)) + center(2);
Zr = reshape(pts(3,:), size(Zc)) + center(3);

h = surf(ax, Xr, Yr, Zr, 'FaceColor', faceColor, 'EdgeColor', 'none', ...
    'FaceAlpha', faceAlpha, 'FaceLighting', 'gouraud', 'AmbientStrength', 0.35, ...
    'SpecularStrength', 0.15, 'DiffuseStrength', 0.75);
end
