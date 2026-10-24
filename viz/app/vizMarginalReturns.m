function H = vizMarginalReturns(ax, R)
%VIZMARGINALRETURNS The diminishing-returns curve of one parameter
% (sweep/marginalReturns.m, 24 Oct 2026): metric vs value with the knee and
% the plateau as labelled vertical lines, the Monte-Carlo-over-courses band
% (mean +- sd, right axis) and its knee spread when present, and the tyre
% grip lo / hi curves as dashed lines when present.
%   H = vizMarginalReturns(ax, R)     ax = axes ([] = a new figure); R from marginalReturns
%   H.line, H.knee, H.plateau, H.band, H.gripLo, H.gripHi, H.current, H.ax
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
c = vizColors();
H = struct('ax', ax, 'line', [], 'knee', [], 'plateau', [], 'band', [], 'kneeSpread', [], 'gripLo', [], 'gripHi', [], 'current', []);
cla(ax); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
u = R.units; if isempty(u), u = '-'; end
yName = 'points'; if ~strcmpi(R.metricName, 'points') && ~strcmpi(R.metricName, 'custom'), yName = [R.metricName ' time [s]']; elseif strcmpi(R.metricName, 'custom'), yName = 'metric'; end
hasBand = isfield(R, 'band') && ~isempty(R.band) && isfield(R.band, 'mean');
if hasBand, yyaxis(ax, 'left'); ax.YColor = c.front; end
% knee spread over the courses (behind everything)
if hasBand && isfield(R, 'kneeSpread') && all(isfinite(R.kneeSpread)) && diff(R.kneeSpread) > 0
    yl = [min(R.metric) max(R.metric)]; if diff(yl) <= 0, yl = yl + [-1 1]; end
    H.kneeSpread = fill(ax, [R.kneeSpread(1) R.kneeSpread(2) R.kneeSpread(2) R.kneeSpread(1)], [yl(1) yl(1) yl(2) yl(2)], c.accent, ...
        'FaceAlpha', 0.12, 'EdgeColor', 'none', 'DisplayName', sprintf('knee over courses %.3g .. %.3g', R.kneeSpread(1), R.kneeSpread(2)));
end
% tyre grip extremes
if isfield(R, 'metricGripLo') && any(isfinite(R.metricGripLo))
    H.gripLo = plot(ax, R.values, R.metricGripLo, '--', 'Color', c.warn, 'LineWidth', 1.2, 'DisplayName', sprintf('grip lo (lambdaMu %.2f), knee %.3g', R.lambdaMu(1), R.kneeGripLo));
end
if isfield(R, 'metricGripHi') && any(isfinite(R.metricGripHi))
    H.gripHi = plot(ax, R.values, R.metricGripHi, '--', 'Color', c.ok, 'LineWidth', 1.2, 'DisplayName', sprintf('grip hi (lambdaMu %.2f), knee %.3g', R.lambdaMu(2), R.kneeGripHi));
end
% the nominal curve
H.line = plot(ax, R.values, R.metric, '-o', 'Color', c.front, 'LineWidth', 1.8, 'MarkerFaceColor', c.front, 'MarkerSize', 5, ...
    'DisplayName', sprintf('%s (%s)', yName, R.direction));
if isfield(R, 'fine') && ~isempty(R.fine.x) && ~strcmp(R.direction, 'flat')
    [xs, o] = sort(R.fine.x);
    base = R.benefit(find(R.values == R.fine.x(1), 1)); if isempty(base), base = min(R.benefit); end
    sgn = getfield_or(R, 'sense', 1);              % benefit = sense * metric
    plot(ax, xs, sgn * (base + R.fine.benefit(o)), '-', 'Color', c.front, 'LineWidth', 0.8, 'HandleVisibility', 'off');
end
% current value
if isfield(R, 'current') && isfinite(R.current.value) && R.current.value >= min(R.values) && R.current.value <= max(R.values)
    yc = interp1(R.values, R.metric, R.current.value, 'pchip');
    H.current = plot(ax, R.current.value, yc, 'd', 'Color', c.neutral, 'MarkerFaceColor', c.neutral, 'MarkerSize', 8, 'DisplayName', sprintf('current %.3g %s', R.current.value, u));
end
% knee / plateau
if isfinite(R.knee)
    H.knee = xline(ax, R.knee, '-', sprintf('knee %.3g %s (%.1f of %.1f gained)', R.knee, u, R.gainToKnee, R.gainTotal), 'Color', c.rear, 'LineWidth', 1.5, ...
        'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'bottom', 'DisplayName', 'knee: diminishing returns start');
end
if isfinite(R.plateau)
    H.plateau = xline(ax, R.plateau, ':', sprintf('plateau %.3g %s (within %.2g of best)', R.plateau, u, R.plateauPts), 'Color', c.neutral, 'LineWidth', 1.5, ...
        'LabelOrientation', 'horizontal', 'LabelVerticalAlignment', 'top', 'DisplayName', 'plateau: nothing left to gain');
end
if isfield(R, 'breakEven') && isfinite(R.breakEven)
    xline(ax, R.breakEven, '-.', sprintf('break-even %.3g %s (%s)', R.breakEven, u, R.costName), 'Color', c.warn, 'LineWidth', 1.2, 'LabelOrientation', 'horizontal', 'HandleVisibility', 'off');
end
ylabel(ax, yName);
% Monte-Carlo band on the right axis (its own scale: Autocross + Endurance points over courses)
if hasBand
    yyaxis(ax, 'right'); ax.YColor = c.accent;
    x = R.values(:)'; m = R.band.mean(:)'; s = R.band.sd(:)';
    H.band = fill(ax, [x fliplr(x)], [m - s, fliplr(m + s)], c.accent, 'FaceAlpha', 0.18, 'EdgeColor', 'none', ...
        'DisplayName', sprintf('courses: mean +- sd (%d per event)', R.band.n));
    plot(ax, x, m, '-', 'Color', c.accent, 'LineWidth', 1.2, 'HandleVisibility', 'off');
    ylabel(ax, 'Autocross + Endurance points over courses');
    yyaxis(ax, 'left');
end
xlabel(ax, sprintf('%s [%s]', R.label, u));
legend(ax, 'Location', 'best');
title(ax, sprintf('%s: where the slope dies', R.label), 'FontWeight', 'normal');
end
