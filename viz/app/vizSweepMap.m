function H = vizSweepMap(ax, out, ttl)
%VIZSWEEPMAP Filled contour of a carSweep2D result with the current car
% and the best cell marked.
c = vizColors();
cla(ax); hold(ax, 'on'); box(ax, 'on'); colorbar(ax, 'off');
Z = out.Z;
if numel(out.xs) > 1 && numel(out.ys) > 1
    contourf(ax, out.xs, out.ys, Z, 14, 'LineColor', [0.2 0.2 0.2], 'HandleVisibility', 'off');
    colormap(ax, flipud(parula)); cb = colorbar(ax); cb.Label.String = metricLabel(out);
elseif numel(out.xs) > 1
    plot(ax, out.xs, Z(1, :), '-o', 'Color', c.front, 'LineWidth', 1.6); ylabel(ax, metricLabel(out));
else
    plot(ax, out.ys, Z(:, 1), '-o', 'Color', c.front, 'LineWidth', 1.6); ylabel(ax, metricLabel(out));
end
if numel(out.xs) > 1 && numel(out.ys) > 1
    plot(ax, out.xBase, out.yBase, 'o', 'MarkerSize', 10, 'MarkerFaceColor', c.neutral, 'MarkerEdgeColor', 'w', 'DisplayName', 'current car');
    plot(ax, out.best.x, out.best.y, 'p', 'MarkerSize', 14, 'MarkerFaceColor', c.ok, 'MarkerEdgeColor', 'k', 'DisplayName', sprintf('best %.4g', out.best.value));
    legend(ax, 'Location', 'best');
    xlabel(ax, out.pathX, 'Interpreter', 'none'); ylabel(ax, out.pathY, 'Interpreter', 'none');
else
    xlabel(ax, out.pathX, 'Interpreter', 'none');
end
if nargin < 3 || isempty(ttl)
    ttl = sprintf('%s map: best %.4g at (%.4g, %.4g), current %.4g', metricLabel(out), out.best.value, out.best.x, out.best.y, baseVal(out));
end
title(ax, ttl, 'FontWeight', 'normal', 'Interpreter', 'none');
H = struct('ax', ax);
end

function s = metricLabel(out)
if isa(out.metric, 'function_handle'), s = out.names{1}; else, s = char(out.metric); end
if any(strcmpi(s, {'Autocross', 'Skidpad', 'Acceleration', 'Endurance'})), s = [s ' time [s]']; end
end

function b = baseVal(out)
if isstruct(out.base), b = out.base.(out.names{1}); else, b = out.base; end
end
