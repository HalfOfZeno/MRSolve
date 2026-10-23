function H = vizAeroBalance(parent, car, opts)
%VIZAEROBALANCE The aero picture (14 Oct 2026), two tiles: (left) downforce
% and drag vs speed at the ride heights the car actually sits at
% (aero/aero_converged.m) against the constants, with the centre of
% pressure on the right axis; (right) the ride-height map: ClA vs front
% ride height at three rear ride heights, the static point marked, the
% rear-wing angle noted.
%
%   H = vizAeroBalance(parent, car)        parent = figure / panel / tiledlayout
c = vizColors();
if nargin < 3, opts = struct(); end
car = carDerive(car); veh = build_vehicle(car); ap = veh.aero;
if isa(parent, 'matlab.graphics.layout.TiledChartLayout'), tl = parent; tl.GridSize = [1 2];
else, tl = tiledlayout(parent, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact'); end
V = linspace(0, 45, 91);
[FdC, FxC] = aero_forces(V, ap);
[Fd, Fx, h, cop] = aero_converged(veh, V, 0);
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
plot(ax1, V * 3.6, Fd, '-', 'Color', c.front, 'LineWidth', 2, 'DisplayName', 'downforce (ride-height converged)');
plot(ax1, V * 3.6, FdC, ':', 'Color', c.front, 'LineWidth', 1.2, 'DisplayName', 'downforce (constants)');
plot(ax1, V * 3.6, Fx, '-', 'Color', c.rear, 'LineWidth', 2, 'DisplayName', 'drag');
yline(ax1, car.mass.total_kg * 9.81, ':', 'Label', 'car weight', 'Color', c.neutral, 'HandleVisibility', 'off');
xlabel(ax1, 'speed [km/h]'); ylabel(ax1, 'force [N]');
yyaxis(ax1, 'right'); plot(ax1, V * 3.6, 100 * cop, '--', 'Color', c.accent, 'LineWidth', 1.4, 'DisplayName', 'centre of pressure, front %');
ylabel(ax1, 'CoP front [%]'); ylim(ax1, [20 80]); ax1.YAxis(2).Color = c.accent;
yyaxis(ax1, 'left');
legend(ax1, 'Location', 'northwest');
i30 = find(V >= 30, 1);
title(ax1, sprintf('Aero at speed: %.0f N at 30 m/s, ride heights %.0f / %.0f -> %.0f / %.0f mm', Fd(i30), ap.rideHeightFront_mm, ap.rideHeightRear_mm, h(i30, 1), h(i30, 2)), 'FontWeight', 'normal');
subtitle(ax1, sprintf('ClA %.2f, CdA %.2f at static ride; rear wing %.1f deg (ref %.1f)', aeroMap(ap, ap.rideHeightFront_mm, ap.rideHeightRear_mm), getfield_or(getfield_or(ap, 'rearWing', struct()), 'angle_deg', 0), getfield_or(getfield_or(ap, 'rearWing', struct()), 'ref_deg', 0)), 'FontSize', 8);
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
hF = linspace(5, 80, 60); hRs = ap.rideHeightRear_mm + [-15 0 15];
for k = 1:3
    ClA = aeroMap(ap, hF, hRs(k) * ones(size(hF)));
    plot(ax2, hF, ClA, '-', 'Color', c.series(k, :), 'LineWidth', 1.6, 'DisplayName', sprintf('rear %.0f mm', hRs(k)));
end
plot(ax2, ap.rideHeightFront_mm, aeroMap(ap, ap.rideHeightFront_mm, ap.rideHeightRear_mm), 'o', 'Color', c.warn, 'MarkerFaceColor', c.warn, 'DisplayName', 'static ride');
xlabel(ax2, 'front ride height [mm]'); ylabel(ax2, 'ClA [m^2]'); legend(ax2, 'Location', 'best');
src = 'map'; if isfield(ap, 'map') && isfield(ap.map, 'source'), src = ap.map.source; end
title(ax2, 'Ride-height map: lift area vs front ride height', 'FontWeight', 'normal'); subtitle(ax2, src, 'FontSize', 8);
H = struct('tl', tl, 'ax', [ax1 ax2], 'Fdown', Fd, 'rideHeight_mm', h, 'cop', cop);
end
