function lgd = drawComponentLegend(ax, hp, thetaBc, pal)
%DRAWCOMPONENTLEGEND Proxy-handle legend for the component color key (the
%   real geometry lines use HandleVisibility off so left/right wishbone
%   legs, rim circles, etc. don't each add a duplicate row). Shared by
%   viz/plotAssembly3D.m (one corner) and viz/plotCarAssembly3D.m (whole
%   car - built once from a representative corner's hardpoints, not once
%   per wheel).
legEntries = {'Upper wishbone', pal.upperWishbone; 'Lower wishbone', pal.lowerWishbone; ...
    'Upright / kingpin', pal.upright; 'Tie-rod', pal.tieRod};
if isfield(hp, 'pushrod') && ~isempty(thetaBc)
    legEntries = [legEntries; {'Pushrod', pal.pushrod; 'Bellcrank', pal.bellcrank; 'Damper', pal.damper}];
end
hLeg = gobjects(size(legEntries, 1), 1);
for i = 1:size(legEntries, 1)
    hLeg(i) = plot3(ax, NaN, NaN, NaN, '-', 'Color', legEntries{i,2}, 'LineWidth', 3, ...
        'DisplayName', legEntries{i,1});
end
lgd = legend(ax, hLeg, 'Location', 'northeastoutside', 'TextColor', pal.text, ...
    'Color', pal.ground, 'EdgeColor', pal.gridLine);
lgd.Box = 'on';
end
