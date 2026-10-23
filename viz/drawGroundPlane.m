function drawGroundPlane(ax, xMin, xMax, yMin, yMax, pal)
%DRAWGROUNDPLANE Shaded ground-plane fill + reference grid at Z=0, sized to
%   the given X/Y bounds. Factored out of viz/plotAssembly3D.m so
%   viz/plotCarAssembly3D.m can draw ONE ground plane sized to the whole
%   car instead of one per corner.
step = 100;
xg = ceil(xMin/step)*step : step : floor(xMax/step)*step;
yg = ceil(yMin/step)*step : step : floor(yMax/step)*step;
patch(ax, [xMin xMax xMax xMin], [yMin yMin yMax yMax], [-1 -1 -1 -1], pal.ground, ...
    'EdgeColor', 'none', 'HandleVisibility', 'off');
for x = xg
    plot3(ax, [x x], [yMin yMax], [0 0], '-', 'Color', pal.gridLine, 'LineWidth', 0.5, 'HandleVisibility', 'off');
end
for y = yg
    plot3(ax, [xMin xMax], [y y], [0 0], '-', 'Color', pal.gridLine, 'LineWidth', 0.5, 'HandleVisibility', 'off');
end
end
