function H = vizClearanceHeatmap(ax, hp, packaging, travelWindowMm)
%VIZCLEARANCEHEATMAP Link-to-tyre clearance over the steer x bump grid as a
% heat map (worst link per cell, from computePackagingClearance.m's
% per-cell output), with the stroke-limited travel window marked - a
% single worst-case number hides WHERE the tight spot is.
%   H = vizClearanceHeatmap(ax, hp, car.derived.packagingFront, [droop bump])
c = vizColors();
Z = packaging.clearanceGrid;
nR = numel(packaging.rack);
travel = nan(size(Z, 1), 1);
for i = 1:size(Z, 1)
    row = packaging.travelGrid(i, :); row = row(isfinite(row));
    if ~isempty(row), travel(i) = mean(row); end
end
% rows with no converged cell: interpolate so the image axis stays monotone
bad = ~isfinite(travel);
if any(bad) && nnz(~bad) >= 2
    travel(bad) = interp1(find(~bad), travel(~bad), find(bad), 'linear', 'extrap');
elseif any(bad)
    travel = packaging.thetaL(:);
end
cla(ax); hold(ax, 'on');
if nR > 1
    H.im = imagesc(ax, packaging.rack, travel, Z, 'AlphaData', isfinite(Z));
    xlabel(ax, 'rack displacement [mm]');
else
    H.im = imagesc(ax, [-1 1], travel, Z, 'AlphaData', isfinite(Z));
    xlabel(ax, 'rear axle: no steer');
    set(ax, 'XTick', []);
end
set(ax, 'YDir', 'normal'); axis(ax, 'tight');
if nargin >= 4 && ~isempty(travelWindowMm), ylim(ax, [travelWindowMm(1) - 20, travelWindowMm(2) + 20]); end
ylabel(ax, 'wheel travel [mm]  (+ bump)');
cb = colorbar(ax); cb.Label.String = 'clearance to tyre [mm] (link centreline)';
lim = max(abs(Z(isfinite(Z)))); if isempty(lim) || lim == 0, lim = 10; end
clim(ax, [-lim lim]);
colormap(ax, clearanceMap());
if nargin >= 4 && ~isempty(travelWindowMm)
    yline(ax, travelWindowMm(1), '--', 'Color', c.accent, 'LineWidth', 1.2, 'Label', 'usable droop', 'LabelHorizontalAlignment', 'left');
    yline(ax, travelWindowMm(2), '--', 'Color', c.accent, 'LineWidth', 1.2, 'Label', 'usable bump', 'LabelHorizontalAlignment', 'left');
end
if any(isfinite(Z(:)))
    [~, k] = min(Z(:)); [i, j] = ind2sub(size(Z), k);
    if nR > 1, xw = packaging.rack(j); else, xw = 0; end
    plot(ax, xw, travel(i), 'p', 'MarkerSize', 13, 'MarkerFaceColor', c.warn, 'MarkerEdgeColor', 'k');
end
title(ax, sprintf('%s corner: worst %.1f mm (%s)', hp.corner, packaging.minClearanceMm, packaging.minClearanceLink), 'FontWeight', 'normal');
H.Z = Z; H.travel = travel;
end

function m = clearanceMap()
n = 128;
neg = [linspace(0.80, 1.00, n/2)', linspace(0.20, 0.88, n/2)', linspace(0.20, 0.60, n/2)'];   % red -> pale
pos = [linspace(0.88, 0.15, n/2)', linspace(0.96, 0.70, n/2)', linspace(0.85, 0.35, n/2)'];   % pale -> green
m = [neg; pos];
end
