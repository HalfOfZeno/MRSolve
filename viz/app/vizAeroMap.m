function h = vizAeroMap(ax, V, k, field)
%VIZAEROMAP One ride-height map of the aero family as filled contours (18 Nov 2026, SHADOW; merge to viz/app).
%
%   h = vizAeroMap(ax, V, k, 'ClA' | 'CoP' | 'CdA' | 'ClA_F' | 'ClA_R')    V = viewAeroPackage payload, k = map index
% X = front ride height, Y = rear ride height (mm). One hue, light to dark (ClA family blue, CoP orange). The marker is
% the static ride-height point with its value. Draws only.
m = V.maps(k); G = m.(field);
cla(ax, 'reset'); hold(ax, 'on');
if strcmp(field, 'CoP'), c = [0.85 0.45 0.15]; unit = 'front share of the downforce'; else, c = [0.20 0.45 0.75]; unit = 'm^2'; end
[~, h.c] = contourf(ax, m.hF_mm, m.hR_mm, G', 12, 'LineColor', [1 1 1], 'LineWidth', 0.4);
t = linspace(0, 1, 64)'; colormap(ax, (1 - t) .* [0.97 0.97 0.97] + t .* (0.75 * c));
cb = colorbar(ax); cb.Label.String = sprintf('%s (%s)', strrep(field, '_', ' '), unit);
s = V.static;
h.static = plot(ax, s.hF_mm, s.hR_mm, 'o', 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'MarkerSize', 7, 'LineWidth', 1.2);
text(ax, s.hF_mm + 1.5, s.hR_mm, sprintf('static: %.3f', m.s.(field)), 'FontSize', 9, 'BackgroundColor', 'w', 'Margin', 1);
xlabel(ax, 'front ride height (mm)'); ylabel(ax, 'rear ride height (mm)');
title(ax, sprintf('%s over the ride heights: %s', strrep(field, '_', ' '), m.label), 'FontWeight', 'normal', 'Interpreter', 'none');
xlim(ax, [min(m.hF_mm) max(m.hF_mm)]); ylim(ax, [min(m.hR_mm) max(m.hR_mm)]); box(ax, 'on'); hold(ax, 'off');
end
