function plot_ggv_surface(ggv_surf, ggv, event_name)
%PLOT_GGV_SURFACE Visualize the true simultaneous-load-transfer GGV
% envelope (build_ggv_surface.m) as 3-D surfaces over (V, ay), with the
% existing ellipse-formula prediction (build_ggv.m + combined_ax_limit.m)
% overlaid as a wireframe for direct visual comparison.
%
%   plot_ggv_surface(ggv_surf, ggv, event_name)
%
%   ggv_surf   : struct from build_ggv_surface.m (fields V, ay_frac,
%                ay_max_pure, ax_accel, ax_brake). NOTE: parameter is
%                named ggv_surf, not "surf" -- this file calls MATLAB's
%                built-in surf() plotting function, which a variable
%                named `surf` would shadow.
%   ggv        : struct from build_ggv.m, for the ellipse-formula overlay
%                (pass [] to skip the overlay and plot ggv_surf alone)
%   event_name : optional string for the figure title
%
% Produces two figures: forward acceleration surface, and braking
% surface, each with lateral acceleration [m/s^2] (NOT the ay_frac used
% internally -- the true, dimensional value) on one horizontal axis and
% speed [m/s] on the other, so the true-surface and ellipse pictures are
% directly comparable in physical units.
%
% See also: build_ggv_surface.m, export_ggv_surface.m, demo_ggv_surface.m,
% plot_gg_diagram.m (the existing 2-D G-G scatter+ellipse-boundary plot).

if nargin < 3, event_name = ''; end

nV = numel(ggv_surf.V);
n_ay = numel(ggv_surf.ay_frac);

% Build a true dimensional ay grid: ay(iV,iAy) = ay_frac(iAy)*ay_max_pure(iV)
[AyFrac, ~] = meshgrid(ggv_surf.ay_frac, ggv_surf.V);
AyMaxPure = repmat(ggv_surf.ay_max_pure(:), 1, n_ay);
Ay = AyFrac .* AyMaxPure;
Vgrid = repmat(ggv_surf.V(:), 1, n_ay);

have_ellipse = ~isempty(ggv);

%% Figure 1: forward acceleration
figure('Name', ['GGV Surface - Acceleration ' event_name], 'Color', 'w');
surf(Ay, Vgrid, ggv_surf.ax_accel, 'FaceAlpha', 0.85, 'EdgeColor', 'none'); hold on
colormap(gca, parula); cb = colorbar; cb.Label.String = 'ax_{accel} [m/s^2]';

if have_ellipse
    ax_ellipse = zeros(nV, n_ay);
    for iV = 1:nV
        [ay_max_s, axa_s, ~] = ggv_lookup(ggv_surf.V(iV), ggv);
        for iAy = 1:n_ay
            ay_actual = Ay(iV, iAy);
            ax_ellipse(iV, iAy) = combined_ax_limit(axa_s, ay_actual, ay_max_s, ggv.tire_ellipse_exp);
        end
    end
    mesh(Ay, Vgrid, ax_ellipse, 'FaceColor', 'none', 'EdgeColor', [0.2 0.2 0.2], ...
        'LineWidth', 0.75);
    legend_txt = {'True simultaneous-load-transfer surface', 'Ellipse-formula prediction (build\_ggv.m)'};
else
    legend_txt = {'True simultaneous-load-transfer surface'};
end

xlabel('Lateral acceleration a_y [m/s^2]');
ylabel('Speed V [m/s]');
zlabel('Forward acceleration a_x [m/s^2]');
title(sprintf('GGV Envelope Surface -- Acceleration -- %s', event_name));
if have_ellipse
    legend(legend_txt, 'Location', 'northeast');
end
view(-40, 25); grid on

%% Figure 2: braking
figure('Name', ['GGV Surface - Braking ' event_name], 'Color', 'w');
surf(Ay, Vgrid, ggv_surf.ax_brake, 'FaceAlpha', 0.85, 'EdgeColor', 'none'); hold on
colormap(gca, autumn); cb = colorbar; cb.Label.String = '|ax_{brake}| [m/s^2]';

if have_ellipse
    axb_ellipse = zeros(nV, n_ay);
    for iV = 1:nV
        [ay_max_s, ~, axb_s] = ggv_lookup(ggv_surf.V(iV), ggv);
        for iAy = 1:n_ay
            ay_actual = Ay(iV, iAy);
            axb_ellipse(iV, iAy) = combined_ax_limit(abs(axb_s), ay_actual, ay_max_s, ggv.tire_ellipse_exp);
        end
    end
    mesh(Ay, Vgrid, axb_ellipse, 'FaceColor', 'none', 'EdgeColor', [0.2 0.2 0.2], ...
        'LineWidth', 0.75);
end

xlabel('Lateral acceleration a_y [m/s^2]');
ylabel('Speed V [m/s]');
zlabel('Braking deceleration magnitude |a_x| [m/s^2]');
title(sprintf('GGV Envelope Surface -- Braking -- %s', event_name));
if have_ellipse
    legend(legend_txt, 'Location', 'northeast');
end
view(-40, 25); grid on

end
