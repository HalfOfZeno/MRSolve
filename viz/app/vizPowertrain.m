function H = vizPowertrain(parent, veh)
%VIZPOWERTRAIN Engine torque/power (unrestricted vs restricted) and wheel
% thrust per gear vs speed, in a 1 x 2 tiled layout.
c = vizColors();
if isa(parent, 'matlab.graphics.layout.TiledChartLayout'), tl = parent; tl.GridSize = [1 2];
else, tl = tiledlayout(parent, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact'); end
ep = veh.engine; dl = veh.driveline;
rpm = linspace(ep.idle_rpm, ep.redline_rpm, 300);
[Tr, Tu] = engine_torque_restricted(rpm, ep);
ax1 = nexttile(tl); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
yyaxis(ax1, 'left');
if ~all(isnan(Tu)), plot(ax1, rpm, Tu, '--', 'Color', c.neutral, 'LineWidth', 1.2, 'DisplayName', 'torque, unrestricted'); end
plot(ax1, rpm, Tr, '-', 'Color', c.front, 'LineWidth', 1.8, 'DisplayName', sprintf('torque, %.1f mm restrictor', ep.restrictor_d_mm));
ylabel(ax1, 'torque [N m]');
yyaxis(ax1, 'right');
plot(ax1, rpm, Tr .* rpm * 2*pi/60 / 1000, '-', 'Color', c.rear, 'LineWidth', 1.4, 'DisplayName', 'power, restricted');
ylabel(ax1, 'power [kW]');
xline(ax1, ep.launch_rpm, ':', 'Label', 'launch rpm', 'Color', c.neutral, 'HandleVisibility', 'off');
xlabel(ax1, 'engine speed [rpm]'); legend(ax1, 'Location', 'southeast');
title(ax1, sprintf('CBR600RR: %.1f kW restricted peak', max(Tr .* rpm * 2*pi/60 / 1000)), 'FontWeight', 'normal');
ax2 = nexttile(tl); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
V = linspace(0.5, 50, 400);
for g = 1:dl.n_gears
    ratio = gear_total_ratio(g, dl);
    rpmG = V / veh.wheel_radius * ratio * 60 / (2*pi);
    ok = rpmG >= ep.min_usable_rpm & rpmG <= ep.redline_rpm;
    Fx = engine_torque_restricted(rpmG, ep) * ratio * dl.driveline_efficiency / veh.wheel_radius;
    Fx(~ok) = NaN;
    plot(ax2, V*3.6, Fx, '-', 'Color', c.series(mod(g-1, 6)+1, :), 'LineWidth', 1.3, 'DisplayName', sprintf('gear %d', g));
end
[FxBest, ~, ~] = wheel_force_at_speed(V, ep, dl, veh.wheel_radius);
plot(ax2, V*3.6, FxBest, 'k:', 'LineWidth', 1.5, 'DisplayName', 'best gear');
[~, Fdrag] = aero_forces(V, veh.aero);
plot(ax2, V*3.6, Fdrag + getfield_or(veh, 'rolling_resistance_coeff', 0)*veh.mass_total*9.81, '--', 'Color', c.warn, 'DisplayName', 'drag + rolling');
xlabel(ax2, 'speed [km/h]'); ylabel(ax2, 'wheel thrust [N]'); legend(ax2, 'Location', 'northeast');
title(ax2, sprintf('Thrust per gear (final drive %.2f)', dl.final_drive), 'FontWeight', 'normal');
H = struct('tl', tl, 'ax', [ax1 ax2]);
end
