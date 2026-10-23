function H = vizGGVSurface(ax, ggv)
%VIZGGVSURFACE The simultaneous (V, ay) envelope surface: forward
% acceleration (upper sheet) and braking (lower sheet) over speed and
% lateral acceleration, with the pure-axis limits as lines.
c = vizColors();
cla(ax); hold(ax, 'on');
if ~(isfield(ggv, 'surface') && ~isempty(ggv.surface))
    text(ax, 0.5, 0.5, 'no GGV surface (build_ggv(..., false))', 'Units', 'normalized', 'HorizontalAlignment', 'center'); return
end
S = ggv.surface;
[VV, FF] = ndgrid(S.V, S.ay_frac);
AY = FF .* repmat(S.ay_max_pure(:), 1, numel(S.ay_frac)) / 9.81;
H.acc = surf(ax, VV*3.6, AY, S.ax_accel/9.81, 'EdgeColor', 'none', 'FaceAlpha', 0.9);
H.brk = surf(ax, VV*3.6, AY, -S.ax_brake/9.81, 'EdgeColor', 'none', 'FaceAlpha', 0.9);
colormap(ax, 'turbo');
plot3(ax, ggv.V*3.6, ggv.ay_max/9.81, zeros(size(ggv.V)), '-', 'Color', c.accent, 'LineWidth', 2);
xlabel(ax, 'speed [km/h]'); ylabel(ax, 'lateral g'); zlabel(ax, 'longitudinal g');
title(ax, 'G-G-V envelope (upper: traction, lower: braking)', 'FontWeight', 'normal');
view(ax, [-35 25]); grid(ax, 'on'); box(ax, 'on');
end
