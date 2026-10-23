function H = vizTires(parent, tp)
%VIZTIRES Tyre model at a glance: lateral force vs slip angle at several
% loads, longitudinal force vs slip ratio, peak friction / peak force vs
% load, and (MF model) camber sensitivity and combined-slip envelope.
c = vizColors();
isMF = isfield(tp, 'model') && strcmp(tp.model, 'mf52');
nT = 3 + 2*isMF;
if isa(parent, 'matlab.graphics.layout.TiledChartLayout'), tl = parent; tl.GridSize = [1 nT];
else, tl = tiledlayout(parent, 1, nT, 'TileSpacing', 'compact', 'Padding', 'compact'); end
Fz = [300 600 1000 1500 2200];
alpha = linspace(-15, 15, 301);
ax1 = nexttile(tl); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
for k = 1:numel(Fz)
    Fy = pacejka_fy(alpha, Fz(k), tp);
    plot(ax1, alpha, Fy, '-', 'Color', c.series(k, :), 'LineWidth', 1.4, 'DisplayName', sprintf('Fz = %d N', Fz(k)));
end
xlabel(ax1, 'slip angle [deg]'); ylabel(ax1, 'lateral force [N]'); legend(ax1, 'Location', 'southeast');
title(ax1, 'F_y vs slip angle', 'FontWeight', 'normal');
ax2 = nexttile(tl); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
kappa = linspace(-30, 30, 301);
for k = 1:numel(Fz)
    Fx = pacejka_fx(kappa, Fz(k), tp);
    plot(ax2, kappa, Fx, '-', 'Color', c.series(k, :), 'LineWidth', 1.4, 'DisplayName', sprintf('Fz = %d N', Fz(k)));
end
xlabel(ax2, 'slip ratio [%]'); ylabel(ax2, 'longitudinal force [N]');
title(ax2, 'F_x vs slip ratio', 'FontWeight', 'normal');
ax3 = nexttile(tl); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
FzV = linspace(100, 2600, 200);
[muy, mux] = tire_mu(FzV, tp);
yyaxis(ax3, 'left'); plot(ax3, FzV, muy, '-', 'Color', c.front, 'LineWidth', 1.6, 'DisplayName', '\mu_y'); plot(ax3, FzV, mux, '--', 'Color', c.front, 'LineWidth', 1.2, 'DisplayName', '\mu_x'); ylabel(ax3, 'peak friction coefficient [-]');
yyaxis(ax3, 'right'); plot(ax3, FzV, muy .* FzV, '-', 'Color', c.rear, 'LineWidth', 1.6, 'DisplayName', 'peak F_y'); ylabel(ax3, 'peak lateral force [N]');
if isMF
    xline(ax3, tp.valid.Fz(2), ':', 'Color', c.warn, 'Label', 'validity limit', 'LabelOrientation', 'horizontal', 'HandleVisibility', 'off');
    title(ax3, 'Load sensitivity (MF 5.2, representative)', 'FontWeight', 'normal');
else
    FzSat = tp.Fz0 * (1 + tp.muy_sens) / (2 * tp.muy_sens);
    xline(ax3, FzSat, ':', 'Color', c.warn, 'Label', sprintf('peak force saturates (%.0f N)', FzSat), 'LabelOrientation', 'horizontal', 'HandleVisibility', 'off');
    title(ax3, 'Load sensitivity (legacy linear model)', 'FontWeight', 'normal');
end
xlabel(ax3, 'vertical load [N]'); legend(ax3, 'Location', 'southwest');
if isMF
    ax4 = nexttile(tl); hold(ax4, 'on'); grid(ax4, 'on'); box(ax4, 'on');
    cam = linspace(-8, 4, 121);
    for k = [2 3 5]
        [Fyp, ~] = tire_peak_forces(Fz(k) * ones(size(cam)), tp, -cam);   % camber toward the turn = -gamma on the outside wheel
        plot(ax4, cam, Fyp ./ Fz(k), '-', 'Color', c.series(k, :), 'LineWidth', 1.4, 'DisplayName', sprintf('Fz = %d N', Fz(k)));
    end
    xlabel(ax4, 'camber of the OUTSIDE wheel [deg] (SAE, neg = top in)'); ylabel(ax4, 'peak F_y / F_z');
    title(ax4, 'Camber sensitivity (peak lateral)', 'FontWeight', 'normal'); legend(ax4, 'Location', 'south');
    ax5 = nexttile(tl); hold(ax5, 'on'); grid(ax5, 'on'); box(ax5, 'on');
    kk = linspace(-0.3, 0.3, 121);
    for a = [2 4 6 8 12]
        [Fx, Fy] = tireForces(a * ones(size(kk)), kk, 1000, 0, tp);
        plot(ax5, Fx, Fy, '-', 'LineWidth', 1.2, 'DisplayName', sprintf('\\alpha = %d deg', a));
    end
    axis(ax5, 'equal'); xlabel(ax5, 'F_x [N]'); ylabel(ax5, 'F_y [N]');
    title(ax5, 'Combined slip at 1000 N (slip ratio swept)', 'FontWeight', 'normal'); legend(ax5, 'Location', 'southeast');
    H = struct('tl', tl, 'ax', [ax1 ax2 ax3 ax4 ax5]);
else
    H = struct('tl', tl, 'ax', [ax1 ax2 ax3]);
end
end
