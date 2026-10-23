function h = vizBand(ax, band, dir, col)
%VIZBAND Shade a target band on an axes: dir 'y' shades y in [band(1) band(2)]
% across the full x-range (and follows axis limits), 'x' the other way.
if nargin < 4, c = vizColors(); col = c.band; end
if strcmp(dir, 'y')
    h = yregion(ax, band(1), band(2), 'FaceColor', col, 'FaceAlpha', 0.15, 'EdgeColor', 'none');
else
    h = xregion(ax, band(1), band(2), 'FaceColor', col, 'FaceAlpha', 0.15, 'EdgeColor', 'none');
end
end
