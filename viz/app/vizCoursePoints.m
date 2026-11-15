function h = vizCoursePoints(ax, V, eventName)
%VIZCOURSEPOINTS Per-course points of one event from a score view (viewScore), real vs generated (dashboard M1).
%
%   h = vizCoursePoints(ax, V, 'autocross' | 'endurance')
% Horizontal bars, one per course sorted by uncapped points: real courses blue, generated grey; the bar label carries
% the pool weight. A dashed line marks the weighted mean, the shaded band +-1 weighted sd (V.courseSpread): how much
% the event result depends on which layout the organisers build. Draws only.
cla(ax, 'reset'); hold(ax, 'on');
C = V.courses.(eventName); sp = V.courseSpread.(eventName);
if isempty(C), title(ax, sprintf('%s: no per-course points in this view', eventName)); hold(ax, 'off'); h = []; return, end
[p, i] = sort([C.pointsUncapped]); C = C(i); n = numel(C);
isReal = strcmp({C.kind}, 'real');
h.real = barh(ax, find(isReal), p(isReal), 0.7, 'FaceColor', [0.20 0.45 0.75], 'EdgeColor', 'none');
h.gen = barh(ax, find(~isReal), p(~isReal), 0.7, 'FaceColor', [0.65 0.65 0.65], 'EdgeColor', 'none');
if isfinite(sp.mean)
    h.band = patch(ax, sp.mean + sp.sd * [-1 1 1 -1], [0.4 0.4 n + 0.6 n + 0.6], [0.9 0.7 0.2], 'FaceAlpha', 0.15, 'EdgeColor', 'none');
    h.mean = plot(ax, [sp.mean sp.mean], [0.4 n + 0.6], '--', 'Color', [0.6 0.4 0.0], 'LineWidth', 1.2);
end
lbl = arrayfun(@(c) sprintf('%s (w %.3f)', c.slug, c.weight), C, 'UniformOutput', false);
ax.YTick = 1:n; ax.YTickLabel = lbl; ax.TickLabelInterpreter = 'none';
xlabel(ax, 'uncapped points');
title(ax, sprintf('%s per course: weighted mean %.1f +- %.1f (min %s, max %s)', eventName, sp.mean, sp.sd, sp.minSlug, sp.maxSlug), ...
    'Interpreter', 'none');
grid(ax, 'on'); hold(ax, 'off');
end
