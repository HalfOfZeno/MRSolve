function h = vizAeroConfigs(ax, V)
%VIZAEROCONFIGS FS 2027 points of the scored aero configurations, best first (18 Nov 2026, SHADOW; merge to viz/app).
%
%   h = vizAeroConfigs(ax, V)     V = viewAeroPackage payload (V.scores: read from the score file, never scored here)
% One row per configuration: capped points (filled, the competition prediction) and uncapped points (open, what an
% optimiser ranks on), joined by a thin line. A dot chart, because the differences are a few points in ~570. Draws only.
S = V.scores; n = numel(S); c = [0.20 0.45 0.75];
cla(ax, 'reset'); hold(ax, 'on');
y = n:-1:1;
plot(ax, [[S.capped]; [S.uncapped]], [y; y], '-', 'Color', [0.7 0.7 0.72], 'LineWidth', 1, 'HandleVisibility', 'off');
h.capped = plot(ax, [S.capped], y, 'o', 'MarkerFaceColor', c, 'MarkerEdgeColor', c, 'MarkerSize', 8, 'DisplayName', 'capped (competition prediction)');
h.uncapped = plot(ax, [S.uncapped], y, 'o', 'MarkerFaceColor', 'w', 'MarkerEdgeColor', c, 'MarkerSize', 8, 'LineWidth', 1.5, 'DisplayName', 'uncapped (ranking)');
for k = 1:n
    text(ax, S(k).uncapped, y(k), sprintf('  %.1f', S(k).uncapped), 'FontSize', 8, 'VerticalAlignment', 'middle');
end
ax.YTick = 1:n; ax.YTickLabel = fliplr({S.label}); ax.TickLabelInterpreter = 'none';
ylim(ax, [0.4 n + 0.6]); xl = [min([S.capped]) max([S.uncapped])]; xlim(ax, xl + [-2 3.5]);
xlabel(ax, 'FS 2027 dynamic points (the axis does not start at zero)');
title(ax, sprintf('Scored aero configurations of %s (%s)', V.specId, V.files.score), 'FontWeight', 'normal', 'Interpreter', 'none');
legend(ax, 'Location', 'southeast'); grid(ax, 'on'); box(ax, 'on'); hold(ax, 'off');
end
