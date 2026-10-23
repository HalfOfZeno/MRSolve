function H = vizMassLayout(ax, car)
%VIZMASSLAYOUT Side view (X-Z) and top view (X-Y) of the component mass
% table: one marker per component, area proportional to its mass, sprung
% items filled, unsprung hollow, the total CG as a cross-hair and the
% sprung CG as a smaller one, the wheelbase and the ground as references.
%
%   H = vizMassLayout(ax, car)     ax: one axes (both views stacked in it)
c = vizColors();
P = massProperties(car);
C = car.mass.components; iD = find(strcmpi({C.name}, 'Driver'), 1); if ~isempty(iD), C(iD).mass_kg = car.mass.driver_kg; end
m = [C.mass_kg]; x = [C.x_mm]; y = [C.y_mm]; z = [C.z_mm]; sp = logical([C.sprung]);
L = car.geometry.wheelbase_m * 1000; R = car.geometry.wheelRadius_m * 1000;
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
dy = 900;                                                     % the top view is drawn dy below the side view
sz = 20 + 600 * m / max(m);
% side view
plot(ax, [-500, L + 500], [0 0], '-', 'Color', c.neutral, 'LineWidth', 1.2, 'HandleVisibility', 'off');
for xw = [0 L], rectangle(ax, 'Position', [xw - R, 0, 2*R, 2*R], 'Curvature', [1 1], 'EdgeColor', c.neutral, 'LineStyle', ':'); end
scatter(ax, x(sp), z(sp), sz(sp), c.front, 'filled', 'MarkerFaceAlpha', 0.6, 'DisplayName', 'sprung');
scatter(ax, x(~sp), z(~sp), sz(~sp), c.rear, 'LineWidth', 1.5, 'DisplayName', 'unsprung');
plot(ax, P.cg_mm(1), P.cg_mm(3), '+', 'Color', c.warn, 'MarkerSize', 18, 'LineWidth', 2.5, 'DisplayName', sprintf('CG %.0f / %.0f mm', P.cg_mm(1), P.cg_mm(3)));
plot(ax, P.sprungCg_mm(1), P.sprungCg_mm(3), 'x', 'Color', c.accent, 'MarkerSize', 12, 'LineWidth', 2, 'DisplayName', 'sprung CG');
for k = 1:numel(C), if m(k) >= 0.04 * sum(m), text(ax, x(k) + 25, z(k) + 25, shortName(C(k).name), 'FontSize', 7, 'Color', c.neutral); end, end
% top view (shifted down)
plot(ax, [-500, L + 500], [-dy -dy], '-', 'Color', c.neutral, 'LineWidth', 1.2, 'HandleVisibility', 'off');
tf = car.geometry.trackFront_m * 1000; tr = car.geometry.trackRear_m * 1000;
plot(ax, [0 0 L L 0], -dy + [-tf tf tr -tr -tf] / 2, ':', 'Color', c.neutral, 'HandleVisibility', 'off');
scatter(ax, x(sp), -dy + y(sp), sz(sp), c.front, 'filled', 'MarkerFaceAlpha', 0.6, 'HandleVisibility', 'off');
scatter(ax, x(~sp), -dy + y(~sp), sz(~sp), c.rear, 'LineWidth', 1.5, 'HandleVisibility', 'off');
plot(ax, P.cg_mm(1), -dy + P.cg_mm(2), '+', 'Color', c.warn, 'MarkerSize', 18, 'LineWidth', 2.5, 'HandleVisibility', 'off');
text(ax, -450, 950, 'side view (X-Z)', 'Color', c.neutral, 'FontSize', 9); text(ax, -450, -dy + 700, 'top view (X-Y, left up)', 'Color', c.neutral, 'FontSize', 9);
axis(ax, 'equal'); xlim(ax, [-600, L + 700]); ylim(ax, [-dy - 800, 1050]);
xlabel(ax, 'X [mm], rearward from the front axle'); ylabel(ax, 'Z [mm] (side)   /   Y [mm] (top)');
title(ax, sprintf('Mass model: %.0f kg total (%.0f car + %.0f driver), %.1f %% front, CG %.0f mm, Izz %.0f kg m^2', ...
    P.total_kg, P.car_kg, P.driver_kg, 100 * P.frontFraction, P.cg_mm(3), P.Izz_kgm2), 'FontWeight', 'normal');
sub = sprintf('%d of %d rows PLACEHOLDER; marker area ~ mass', P.placeholderRows, numel(C));
if ~(isfield(car.mass, 'useComponents') && car.mass.useComponents), sub = [sub '   (mass model OFF for this car: a scalar was edited; the table is a record only)']; end
subtitle(ax, sub, 'FontSize', 8);
legend(ax, 'Location', 'northeast');
H = struct('ax', ax, 'props', P);
end

function s = shortName(n)
s = regexprep(n, '\s*\(.*$', ''); s = regexprep(s, ',.*$', '');
if numel(s) > 18, s = [s(1:17) '.']; end
end
