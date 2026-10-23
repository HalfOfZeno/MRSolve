function H = vizTornado(ax, results, tBase, ttl)
%VIZTORNADO Tornado chart into an axes: one bar per parameter from its
% low-value to high-value lap-time change, most sensitive at the top.
c = vizColors();
if nargin < 4 || isempty(ttl), ttl = sprintf('Lap-time sensitivity (baseline %.3f s)', tBase); end
[~, order] = sort([results.impact], 'ascend'); r = results(order); n = numel(r);
cla(ax); hold(ax, 'on');
dl = [r.dt_low]; dh = [r.dt_high];
for k = 1:n
    lo = min(dl(k), dh(k)); hi = max(dl(k), dh(k));
    patch(ax, [lo hi hi lo], k + [-0.35 -0.35 0.35 0.35], c.neutral, 'FaceAlpha', 0.25, 'EdgeColor', 'none');
    plot(ax, dl(k), k, 'o', 'MarkerFaceColor', c.rear, 'MarkerEdgeColor', 'none', 'MarkerSize', 8);
    plot(ax, dh(k), k, 's', 'MarkerFaceColor', c.front, 'MarkerEdgeColor', 'none', 'MarkerSize', 8);
    text(ax, hi, k, sprintf('  %+.3f / %+.3f s', dl(k), dh(k)), 'FontSize', 8, 'VerticalAlignment', 'middle');
end
xline(ax, 0, '-', 'Color', c.neutral);
set(ax, 'YTick', 1:n, 'YTickLabel', {r.name}); ylim(ax, [0.4 n + 0.6]);
xlabel(ax, 'lap-time change [s]  (o = parameter low, square = parameter high)'); grid(ax, 'on'); box(ax, 'on');
title(ax, ttl, 'FontWeight', 'normal');
H = struct('ax', ax);
end
