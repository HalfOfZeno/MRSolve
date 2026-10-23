function H = vizGGOnEnvelope(ax, res, ggv)
%VIZGGONENVELOPE G-G scatter of a lap coloured by speed, over the GGV
% envelope slices at five speeds (dashed) - shows how much of the available
% envelope the lap actually used.
c = vizColors();
cla(ax); hold(ax, 'on');
H.sc = scatter(ax, res.lat_g, res.long_g, 12, res.V*3.6, 'filled', 'MarkerFaceAlpha', 0.7);
colormap(ax, 'turbo'); cb = colorbar(ax); cb.Label.String = 'speed [km/h]';
speeds = linspace(ggv.V(2), ggv.V(end), 5);
theta = linspace(0, 2*pi, 181);
haveS = isfield(ggv, 'surface') && ~isempty(ggv.surface);
for Vs = speeds
    [aymax, axa, axb] = ggv_lookup(Vs, ggv);
    ayq = aymax * abs(sin(theta));
    if haveS
        [top, bot] = ggv_surface_lookup(Vs, ayq, ggv.surface); top = top/9.81; bot = -bot/9.81;
    else
        top = combined_ax_limit(axa, ayq, aymax, ggv.tire_ellipse_exp)/9.81;
        bot = -combined_ax_limit(abs(axb), ayq, aymax, ggv.tire_ellipse_exp)/9.81;
    end
    env = top; env(cos(theta) < 0) = bot(cos(theta) < 0);
    plot(ax, aymax/9.81 * sin(theta), env, '--', 'Color', c.neutral, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    text(ax, 0, max(env), sprintf(' %.0f km/h', Vs*3.6), 'FontSize', 7, 'Color', c.neutral, 'HorizontalAlignment', 'left');
end
xlabel(ax, 'lateral g'); ylabel(ax, 'longitudinal g'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
title(ax, 'G-G diagram on the envelope', 'FontWeight', 'normal');
end
