function plot_gg_diagram(res, ggv, event_name)
%PLOT_GG_DIAGRAM G-G scatter (achieved) with the theoretical GGV boundary
% overlaid at a few representative speeds.
%
% The dashed boundary is the one the solver actually uses: the (V, ay)
% surface from build_ggv_surface.m (via ggv_surface_lookup.m) when
% ggv.surface exists -- CHANGED 2026-09-24 (review R1-L11), it used to be
% the ellipse-formula approximation even then -- otherwise the ellipse
% combination of the pure-axis limits (combined_ax_limit.m), which is what
% the solver falls back to in that case.
if nargin < 3, event_name = ''; end

figure('Name', ['G-G Diagram - ' event_name], 'Color', 'w');
scatter(res.lat_g, res.long_g, 14, res.V*3.6, 'filled'); hold on
cb = colorbar; cb.Label.String = 'Speed [km/h]';

speeds_to_show = linspace(ggv.V(2), ggv.V(end), 5);
theta = linspace(0, 2*pi, 200);
have_surface = isfield(ggv, 'surface') && ~isempty(ggv.surface);
for Vs = speeds_to_show
    [ay_max_s, axa_s, axb_s] = ggv_lookup(Vs, ggv);
    ay_b = ay_max_s/9.81;
    ay_q = ay_max_s*abs(sin(theta));
    if have_surface
        [top, bot] = ggv_surface_lookup(Vs, ay_q, ggv.surface);
        top = top/9.81;  bot = -bot/9.81;
    else
        top = combined_ax_limit(axa_s, ay_q, ay_max_s, ggv.tire_ellipse_exp)/9.81;
        bot = -combined_ax_limit(abs(axb_s), ay_q, ay_max_s, ggv.tire_ellipse_exp)/9.81;
    end
    lat = ay_b .* sin(theta);
    long_env = top; long_env(cos(theta) < 0) = bot(cos(theta) < 0);
    plot(lat, long_env, '--', 'Color', [0.6 0.6 0.6]);
end

xlabel('Lateral g'); ylabel('Longitudinal g');
title(sprintf('G-G Diagram -- %s (dashed = GGV boundary at sample speeds)', event_name));
axis equal; grid on

end
