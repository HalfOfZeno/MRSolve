function H = vizTransientTraces(parent, res)
%VIZTRANSIENTTRACES Time-domain traces of a transient lap: speed vs QSS
% target, steer / sideslip / yaw rate, roll / pitch, slip angles, path error.
c = vizColors();
L = res.transient; t = L.t;
% a sixth tile with the tyre temperatures when the thermal model was on
thermal = isfield(L, 'tyreT_C') && isfield(L, 'M') && isfield(L.M, 'thermalOn') && L.M.thermalOn > 0.5;
nT = 5 + double(thermal);
if isa(parent, 'matlab.graphics.layout.TiledChartLayout'), tl = parent; tl.GridSize = [nT 1];
else, tl = tiledlayout(parent, nT, 1, 'TileSpacing', 'tight', 'Padding', 'compact'); end
ax1 = nexttile(tl); hold(ax1, 'on'); grid(ax1, 'on');
plot(ax1, t, L.V*3.6, 'Color', c.front, 'LineWidth', 1.5, 'DisplayName', 'transient');
plot(ax1, t, L.Vt*3.6, ':', 'Color', c.neutral, 'LineWidth', 1.2, 'DisplayName', 'driver target');
plot(ax1, t, interp1(res.qss.s, res.qss.V, min(L.s, res.qss.s(end)))*3.6, '--', 'Color', c.rear, 'LineWidth', 1, 'DisplayName', 'QSS');
ylabel(ax1, 'V [km/h]'); legend(ax1, 'Location', 'eastoutside');
S = L.summary;
if S.offTrack, ot = ", OFF TRACK"; else, ot = ""; end
title(ax1, sprintf("transient %.3f s vs QSS %.3f s   (path error rms %.2f m, max %.2f m%s)", res.lap_time, S.qssLapTime, S.pathErrorRms_m, S.maxPathError_m, ot), "FontWeight", "normal");
ax2 = nexttile(tl); hold(ax2, 'on'); grid(ax2, 'on');
plot(ax2, t, L.delta_deg, 'Color', c.front, 'DisplayName', 'steer [deg]');
plot(ax2, t, L.beta_deg, 'Color', c.rear, 'DisplayName', 'sideslip [deg]');
plot(ax2, t, rad2deg(L.r) / 10, 'Color', c.accent, 'DisplayName', 'yaw rate [deg/s] / 10');
if S.steerExceedsRack, yline(ax2, S.rackSteerLimit_deg, ':', 'Color', c.warn, 'Label', 'rack limit', 'HandleVisibility', 'off'); yline(ax2, -S.rackSteerLimit_deg, ':', 'Color', c.warn, 'HandleVisibility', 'off'); end
ylabel(ax2, 'deg'); legend(ax2, 'Location', 'eastoutside');
ax3 = nexttile(tl); hold(ax3, 'on'); grid(ax3, 'on');
plot(ax3, t, L.phi_deg, 'Color', c.front, 'DisplayName', 'roll (left down +)');
plot(ax3, t, L.theta_deg, 'Color', c.rear, 'DisplayName', 'pitch (nose down +)');
plot(ax3, t, L.z*1000, 'Color', c.neutral, 'DisplayName', 'heave [mm]');
ylabel(ax3, 'deg / mm'); legend(ax3, 'Location', 'eastoutside');
ax4 = nexttile(tl); hold(ax4, 'on'); grid(ax4, 'on');
plot(ax4, t, L.alpha_deg(1, :), 'Color', c.front, 'DisplayName', 'FL'); plot(ax4, t, L.alpha_deg(2, :), 'Color', c.frontR, 'DisplayName', 'FR');
plot(ax4, t, L.alpha_deg(3, :), 'Color', c.rear, 'DisplayName', 'RL'); plot(ax4, t, L.alpha_deg(4, :), 'Color', c.rearR, 'DisplayName', 'RR');
ylabel(ax4, 'slip angle [deg]'); legend(ax4, 'Location', 'eastoutside');
ax5 = nexttile(tl); hold(ax5, 'on'); grid(ax5, 'on');
area(ax5, t, L.throttle, 'FaceColor', c.ok, 'FaceAlpha', 0.4, 'EdgeColor', 'none', 'DisplayName', 'throttle');
area(ax5, t, -L.brake, 'FaceColor', c.warn, 'FaceAlpha', 0.4, 'EdgeColor', 'none', 'DisplayName', 'brake');
plot(ax5, t, L.e_lat, 'Color', c.accent, 'LineWidth', 1, 'DisplayName', 'path error [m]');
ylabel(ax5, '-'); xlabel(ax5, 'time [s]'); legend(ax5, 'Location', 'eastoutside');
axs = [ax1 ax2 ax3 ax4 ax5];
if thermal
    ax6 = nexttile(tl); hold(ax6, 'on'); grid(ax6, 'on');
    plot(ax6, t, L.tyreT_C(1, :), 'Color', c.front, 'DisplayName', 'FL'); plot(ax6, t, L.tyreT_C(2, :), 'Color', c.frontR, 'DisplayName', 'FR');
    plot(ax6, t, L.tyreT_C(3, :), 'Color', c.rear, 'DisplayName', 'RL'); plot(ax6, t, L.tyreT_C(4, :), 'Color', c.rearR, 'DisplayName', 'RR');
    yline(ax6, L.M.tyreTopt, ':', 'Color', c.neutral, 'Label', 'optimum', 'HandleVisibility', 'off');
    ylabel(ax6, 'tyre T [C]'); xlabel(ax6, 'time [s]'); xlabel(ax5, ''); legend(ax6, 'Location', 'eastoutside');
    axs(end+1) = ax6;
end
linkaxes(axs, 'x'); xlim(ax1, [t(1) t(end)]);
H = struct('tl', tl, 'ax', axs);
end
