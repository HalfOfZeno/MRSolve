function H = vizMonteCarlo(parent, mc, opts)
%VIZMONTECARLO The Monte Carlo over rule courses as four tiles per event
% (16 Oct 2026): run time on every course (courses sorted by the baseline's
% time, one line per car), where the time goes by feature type (stacked
% share per car), the compared cars' time delta per course with its mean,
% and the points each car scores with the best car setting Tmin.
%   H = vizMonteCarlo(parent, mc)       parent = figure / panel / tiledlayout
%   H = vizMonteCarlo(parent, mc, opts) opts.event ('autocross' | 'endurance',
%                                       default: the first in mc.events)
if nargin < 3 || isempty(opts), opts = struct(); end
c = vizColors();
ev = lower(getfield_or(opts, 'event', mc.events{1}));
E = mc.(ev); names = mc.cars; nC = numel(names); nT = size(E.time_s, 2);
if isa(parent, 'matlab.graphics.layout.TiledChartLayout'), tl = parent; tl.GridSize = [2 2];
else, tl = tiledlayout(parent, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact'); end
H = struct('tl', tl, 'ax', gobjects(1, 4));
[~, order] = sort(E.time_s(1, :));
% 1. times per course
ax = nexttile(tl, 1); H.ax(1) = ax; hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
for k = 1:nC
    plot(ax, 1:nT, E.time_s(k, order), '-o', 'Color', c.series(mod(k - 1, 6) + 1, :), 'LineWidth', 1.5, 'MarkerFaceColor', c.series(mod(k - 1, 6) + 1, :), 'MarkerSize', 4, 'DisplayName', names{k});
end
xlabel(ax, 'course (sorted by the baseline''s time)'); ylabel(ax, 'time [s]'); legend(ax, 'Location', 'best');
title(ax, sprintf('%s: %d rule courses, baseline %.2f +- %.2f s', ev, nT, mean(E.time_s(1, :)), std(E.time_s(1, :))), 'FontWeight', 'normal');
% 2. feature share
ax = nexttile(tl, 2); H.ax(2) = ax; hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
hb = barh(ax, 1:nC, 100 * E.featureTime, 'stacked');
for i = 1:numel(hb), hb(i).FaceColor = c.series(mod(i - 1, 6) + 1, :); hb(i).EdgeColor = 'none'; hb(i).DisplayName = E.featureTypes{i}; end
set(ax, 'YTick', 1:nC, 'YTickLabel', names, 'YDir', 'reverse'); xlabel(ax, 'share of the time [%]'); xlim(ax, [0 100]);
legend(ax, 'Location', 'southoutside', 'Orientation', 'horizontal', 'NumColumns', 3);
title(ax, 'where the time goes (mean over the courses)', 'FontWeight', 'normal');
% 3. deltas
ax = nexttile(tl, 3); H.ax(3) = ax; hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
if nC > 1
    for k = 2:nC
        d = E.delta_s(k - 1, order);
        bar(ax, (1:nT) + (k - 2) * 0.8 / (nC - 1) - 0.4 + 0.4 / (nC - 1), d, 0.8 / (nC - 1), 'FaceColor', c.series(mod(k - 1, 6) + 1, :), 'EdgeColor', 'none', 'DisplayName', sprintf('%s: %+.3f s mean, faster on %d/%d', names{k}, mean(d), nnz(d < 0), nT));
        yline(ax, mean(d), '--', 'Color', c.series(mod(k - 1, 6) + 1, :), 'HandleVisibility', 'off');
    end
    yline(ax, 0, '-', 'Color', c.neutral, 'HandleVisibility', 'off');
    legend(ax, 'Location', 'best'); ylabel(ax, 'time vs baseline [s] (negative = faster)');
else
    text(ax, 0.5, 0.5, 'no compared car (opts.compare)', 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral);
end
xlabel(ax, 'course'); title(ax, 'the change, course by course', 'FontWeight', 'normal');
% 4. points
ax = nexttile(tl, 4); H.ax(4) = ax; hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
for k = 1:nC
    plot(ax, 1:nT, E.points(k, order), '-s', 'Color', c.series(mod(k - 1, 6) + 1, :), 'LineWidth', 1.2, 'MarkerFaceColor', c.series(mod(k - 1, 6) + 1, :), 'MarkerSize', 4, 'DisplayName', sprintf('%s: %.1f mean', names{k}, mean(E.points(k, :))));
end
xlabel(ax, 'course'); ylabel(ax, 'points (best car on the course = Tmin)'); legend(ax, 'Location', 'best');
title(ax, ternary(strcmp(ev, 'autocross'), 'D.11.4 points', 'D.12.13 points (laps score assumed full)'), 'FontWeight', 'normal');
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
