function H = vizGlobalSensitivity(ax, out, ttl)
%VIZGLOBALSENSITIVITY Horizontal bars of a carGlobalSensitivity result:
% signed SRC (linear share, sign = direction) and, for a Sobol run, the
% total-effect index ST next to it (interactions = ST - S1).
c = vizColors();
cla(ax); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on'); colorbar(ax, 'off'); ylabel(ax, '');
T = out.ranking;
n = height(T);
y = n:-1:1;
if ismember('ST', T.Properties.VariableNames)
    barh(ax, y - 0.2, T.ST, 0.38, 'FaceColor', c.neutral, 'EdgeColor', 'none', 'DisplayName', 'Sobol total effect S_T');
    barh(ax, y + 0.2, T.S1, 0.38, 'FaceColor', c.accent, 'EdgeColor', 'none', 'DisplayName', 'Sobol first order S_1');
    xlabel(ax, 'share of the metric variance over the design box');
    ttlDef = sprintf('Global sensitivity (Sobol, %d runs): R^2 of the linear fit %.2f', size(out.X, 1), out.R2);
else
    src = T.SRC;
    pos = src >= 0;
    barh(ax, y(pos), src(pos), 0.6, 'FaceColor', c.warn, 'EdgeColor', 'none', 'DisplayName', 'SRC > 0: raising it raises the metric');
    barh(ax, y(~pos), src(~pos), 0.6, 'FaceColor', c.ok, 'EdgeColor', 'none', 'DisplayName', 'SRC < 0: raising it lowers the metric');
    plot(ax, T.PRCC, y, 'kd', 'MarkerFaceColor', 'w', 'MarkerSize', 6, 'DisplayName', 'partial rank correlation');
    xlabel(ax, 'standardized regression coefficient (per 1 sd of the parameter over its box)');
    ttlDef = sprintf('Global sensitivity (LHS, %d runs): R^2 of the linear fit %.2f (low = nonlinear / interacting)', size(out.X, 1), out.R2);
end
set(ax, 'YTick', 1:n, 'YTickLabel', flipud(cellstr(T.parameter)), 'TickLabelInterpreter', 'none');
ylim(ax, [0.4 n + 0.6]);
xline(ax, 0, '-', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
legend(ax, 'Location', 'southoutside');
if nargin < 3 || isempty(ttl), ttl = ttlDef; end
title(ax, ttl, 'FontWeight', 'normal', 'Interpreter', 'none');
H = struct('ax', ax);
end
