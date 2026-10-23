function H = vizTelemetryStack(parent, res, veh)
%VIZTELEMETRYSTACK Distance-based telemetry stack (speed, g's, pedals,
% gear/rpm, four tyre loads) with linked x-axes.
%   H = vizTelemetryStack(parentPanel, res, veh)
c = vizColors();
if isa(parent, 'matlab.graphics.layout.TiledChartLayout')
    tl = parent; tl.GridSize = [5 1];
else
    tl = tiledlayout(parent, 5, 1, 'TileSpacing', 'tight', 'Padding', 'compact');
end
s = res.s;
ax1 = nexttile(tl); plot(ax1, s, res.V*3.6, 'Color', c.front, 'LineWidth', 1.6); ylabel(ax1, 'V [km/h]'); grid(ax1, 'on');
title(ax1, sprintf('lap %.3f s   top %.1f km/h', res.lap_time, res.top_speed*3.6), 'FontWeight', 'normal');
ax2 = nexttile(tl); hold(ax2, 'on'); plot(ax2, s, res.long_g, 'Color', c.rear, 'LineWidth', 1.2, 'DisplayName', 'long g');
plot(ax2, s, res.lat_g, 'Color', c.front, 'LineWidth', 1.2, 'DisplayName', 'lat g'); ylabel(ax2, 'g'); grid(ax2, 'on'); legend(ax2, 'Location', 'eastoutside');
ax3 = nexttile(tl); hold(ax3, 'on'); area(ax3, s, res.throttle, 'FaceColor', c.ok, 'FaceAlpha', 0.5, 'EdgeColor', 'none', 'DisplayName', 'throttle');
area(ax3, s, -res.brake, 'FaceColor', c.warn, 'FaceAlpha', 0.5, 'EdgeColor', 'none', 'DisplayName', 'brake'); ylabel(ax3, 'pedal [-]'); ylim(ax3, [-1 1]); grid(ax3, 'on'); legend(ax3, 'Location', 'eastoutside');
ax4 = nexttile(tl); yyaxis(ax4, 'left'); stairs(ax4, s, res.gear, 'LineWidth', 1.2); ylabel(ax4, 'gear'); ylim(ax4, [0 max(res.gear)+1]);
yyaxis(ax4, 'right'); plot(ax4, s, res.rpm, 'LineWidth', 1); ylabel(ax4, 'rpm'); grid(ax4, 'on');
ax5 = nexttile(tl); hold(ax5, 'on');
plot(ax5, s, res.Fz_FL, 'Color', c.front, 'DisplayName', 'FL'); plot(ax5, s, res.Fz_FR, 'Color', c.frontR, 'DisplayName', 'FR');
plot(ax5, s, res.Fz_RL, 'Color', c.rear, 'DisplayName', 'RL'); plot(ax5, s, res.Fz_RR, 'Color', c.rearR, 'DisplayName', 'RR');
ylabel(ax5, 'Fz [N]'); xlabel(ax5, 'distance [m]'); grid(ax5, 'on'); legend(ax5, 'Location', 'eastoutside');
if nargin >= 3 && ~isempty(veh)
    tp = veh.tire;
    if isfield(tp, 'muy_sens')
        FzSat = tp.Fz0 * (1 + tp.muy_sens) / (2 * tp.muy_sens);
        yline(ax5, FzSat, ':', 'Color', c.neutral, 'Label', 'tyre model peak-force saturation', 'HandleVisibility', 'off');
    elseif isfield(tp, 'valid')
        yline(ax5, tp.valid.Fz(2), ':', 'Color', c.neutral, 'Label', 'tyre model validity limit', 'HandleVisibility', 'off');
    end
end
linkaxes([ax1 ax2 ax3 ax4 ax5], 'x'); xlim(ax1, [s(1) s(end)]);
H = struct('tl', tl, 'ax', [ax1 ax2 ax3 ax4 ax5]);
end
