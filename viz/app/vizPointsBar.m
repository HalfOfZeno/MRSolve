function H = vizPointsBar(ax, all)
%VIZPOINTSBAR Event points (when competition benchmarks are known) or event
% times (when not) as a bar chart, with the maximum points as ghost bars.
c = vizColors();
cla(ax); hold(ax, 'on');
names = {'Accel', 'Skidpad', 'Autocross', 'Endurance', 'Efficiency'};
maxPts = [100 75 125 275 100];
sc = all.scores;
pts = [nz(sc.accel) nz(sc.skidpad) nz(sc.autocross) nz(sc.endurance) nz(sc.efficiency)];
have = ~isnan(pts);
X = categorical(names, names);
if any(have)
    H.ghost = bar(ax, X, maxPts, 0.6, 'FaceColor', c.neutral, 'FaceAlpha', 0.15, 'EdgeColor', c.neutral, 'DisplayName', 'max');
    p = pts; p(~have) = 0;
    H.bar = bar(ax, X, p, 0.45, 'FaceColor', c.accent, 'DisplayName', 'scored');
    for k = find(have), text(ax, k, p(k), sprintf(' %.0f', p(k)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8); end
    for k = find(~have), text(ax, k, 5, 'no bench', 'HorizontalAlignment', 'center', 'FontSize', 8, 'Color', c.neutral, 'Rotation', 90); end
    ylabel(ax, 'points'); title(ax, sprintf('Points from available events: %.0f (max %d)', all.total.sum, sum(maxPts)), 'FontWeight', 'normal');
else
    t = [all.accel.res.lap_time, all.skidpad.res.lap_time, all.autocross.res.lap_time, all.endurance.res.lap_time];
    X = categorical(names(1:4), names(1:4));
    H.bar = bar(ax, X, t, 0.5, 'FaceColor', c.accent);
    for k = 1:4, text(ax, k, t(k), sprintf(' %.2f s', t(k)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8); end
    ylabel(ax, 'time [s] (log scale)'); set(ax, 'YScale', 'log');
    title(ax, 'Event times (enter competition Tmin values to score points, D.9-D.13)', 'FontWeight', 'normal');
end
grid(ax, 'on'); box(ax, 'on');
end
function v = nz(x), if isempty(x), v = NaN; else, v = x; end, end
