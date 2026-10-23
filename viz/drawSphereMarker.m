function h = drawSphereMarker(ax, center, radius, faceColor)
%DRAWSPHEREMARKER Small shaded sphere at a ball-joint location. Ball joints
%   ARE physically spherical bearings, so this is both more realistic and
%   more legible than a flat 2-D marker once the scene has real lighting -
%   see plotAssembly3D.m.
[X, Y, Z] = sphere(10);
h = surf(ax, X*radius + center(1), Y*radius + center(2), Z*radius + center(3), ...
    'FaceColor', faceColor, 'EdgeColor', 'none', 'FaceLighting', 'gouraud', ...
    'AmbientStrength', 0.45, 'SpecularStrength', 0.5, 'DiffuseStrength', 0.7);
end
