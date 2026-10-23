function drawChassisEnvelope(ax, vp, pal)
%DRAWCHASSISENVELOPE Draws the PLACEHOLDER Side Impact Structure keep-out
%   zone (metrics/computeChassisPackaging.m) as a translucent box in the
%   given axes, alongside the suspension linkage drawn by
%   viz/plotAssembly3D.m / viz/plotCarAssembly3D.m.
%
%   WHY THIS EXISTS: computeChassisPackaging.m already reports a numeric
%   clearance for any fixed suspension pickup that intrudes on this rule-
%   mandated zone (e.g. "front tie-rod inner: -2.7mm, inside the zone" on
%   the shipped placeholder hardpoints) - but a signed number is easy to
%   misjudge at a glance, and it says nothing about WHICH direction would
%   fix it. Drawing the actual zone as a box in the SAME 3-D view as the
%   suspension linkage answers both instantly: you can see whether a point
%   pokes through a wall, and which wall - the natural next question a
%   chassis designer asks after "is there a problem". It also lets someone
%   who isn't fluent in this tool's coordinate/metric conventions read the
%   same picture at a glance in a design review, rather than needing the
%   printed table explained to them.
%
%   Deliberately styled DIFFERENTLY from every real suspension component
%   (translucent fill, dashed wireframe edges, the palette's WARNING
%   colour - never a real-component colour) so it reads unmistakably as a
%   placeholder ASSUMPTION overlaid on real geometry, not as measured
%   chassis CAD - conflating the two would be actively misleading. See
%   metrics/computeChassisPackaging.m's header for exactly which parts of
%   this box are a REAL rule number (the height band, 290-345mm, FSAE
%   Rules 2027 V1.0 F.6.4.4.b / F.7.5.1-3) vs PLACEHOLDER
%   (vp.chassisFrontHoopX / vp.chassisMainHoopX / vp.chassisSideHalfWidth,
%   ASSUMED-CHASSIS-1/2/3).
%
%   The box is symmetric about the car centerline (Y=0 to +-yHalf) exactly
%   like computeChassisPackaging.m's own inside/outside test, so what you
%   see here and what that function reports always agree by construction -
%   the same design principle already used for the tyre/packaging-
%   clearance picture (see viz/plotAssembly3D.m's header).
zLo = 290; zHi = 345;   % mm, REAL rule value - see header
xLo = vp.chassisFrontHoopX;
xHi = vp.chassisMainHoopX;
yHalf = vp.chassisSideHalfWidth;

envColor = pal.warn;

xs = [xLo xHi]; ys = [-yHalf yHalf]; zs = [zLo zHi];
[X, Y, Z] = ndgrid(xs, ys, zs);
verts = [X(:) Y(:) Z(:)];
% ndgrid linear order: 1=(xLo,-y,zLo) 2=(xHi,-y,zLo) 3=(xLo,y,zLo) 4=(xHi,y,zLo)
%                       5=(xLo,-y,zHi) 6=(xHi,-y,zHi) 7=(xLo,y,zHi) 8=(xHi,y,zHi)
faces = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
patch(ax, 'Vertices', verts, 'Faces', faces, 'FaceColor', envColor, 'FaceAlpha', 0.10, ...
    'EdgeColor', 'none', 'HandleVisibility', 'off');

edges = [1 2; 2 4; 4 3; 3 1; 5 6; 6 8; 8 7; 7 5; 1 5; 2 6; 4 8; 3 7];
for e = 1:size(edges, 1)
    p1 = verts(edges(e,1), :); p2 = verts(edges(e,2), :);
    plot3(ax, [p1(1) p2(1)], [p1(2) p2(2)], [p1(3) p2(3)], '--', ...
        'Color', envColor, 'LineWidth', 1.2, 'HandleVisibility', 'off');
end

text(ax, mean(xs), 0, zHi + 15, 'SIS keep-out zone (placeholder - see computeChassisPackaging.m)', ...
    'Color', envColor, 'FontSize', 8, 'FontAngle', 'italic', 'HorizontalAlignment', 'center', ...
    'HandleVisibility', 'off');
end
