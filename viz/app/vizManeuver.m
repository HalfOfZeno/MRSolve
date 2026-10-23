function H = vizManeuver(parent, out, kind)
%VIZMANEUVER Traces of a transient manoeuvre (maneuverStepSteer /
% maneuverSlalom / maneuverTrailBrake output) in a panel or tiled layout.
%
%   vizManeuver(parent, out, 'step')     steer, yaw rate, lateral g, sideslip
%                                        / roll, tyre utilisation vs time
%   vizManeuver(parent, out, 'slalom')   path with cones + steer / yaw rate,
%                                        sideslip / roll, utilisation vs time
%   vizManeuver(parent, out, 'trail')    speed vs target, long / lat g,
%                                        pedals, yaw rate / sideslip, wheel
%                                        loads, utilisation vs distance
c = vizColors();
L = out.res; M = L.M; t = L.t;
if isa(parent, 'matlab.graphics.layout.TiledChartLayout'), delete(parent.Children); tl = parent; else, delete(parent.Children); tl = []; end
switch lower(kind)
    case 'step'
        if isempty(tl), tl = tiledlayout(parent, 5, 1, 'TileSpacing', 'tight', 'Padding', 'compact'); else, tl.GridSize = [5 1]; end
        a0 = nexttile(tl); hold(a0, 'on'); grid(a0, 'on');
        plot(a0, t, L.delta_deg, 'Color', c.neutral, 'LineWidth', 1.4, 'DisplayName', 'road-wheel steer');
        ylabel(a0, 'steer [deg]'); legend(a0, 'Location', 'eastoutside');
        title(a0, sprintf('Step steer %.2f deg at %.0f km/h: %s   (overshoot %.0f %%, response %.2f s, settling %.2f s, \\zeta_{eq} %.2f)', ...
            out.delta_deg, out.V*3.6, out.verdict, out.rOvershoot_pct, out.responseTime_s, out.settlingTime_s, out.dampingRatio), 'FontWeight', 'normal');
        a1 = nexttile(tl); hold(a1, 'on'); grid(a1, 'on');
        plot(a1, t, rad2deg(L.r), 'Color', c.front, 'LineWidth', 1.6, 'DisplayName', 'yaw rate');
        yline(a1, out.rSS_degps, ':', 'Color', c.front, 'Label', sprintf('r_{ss} %.1f deg/s', out.rSS_degps), 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
        ylabel(a1, 'yaw rate [deg/s]'); legend(a1, 'Location', 'eastoutside');
        a2 = nexttile(tl); hold(a2, 'on'); grid(a2, 'on');
        plot(a2, t, L.ay / M.g, 'Color', c.ok, 'LineWidth', 1.5, 'DisplayName', 'lateral acceleration'); ylabel(a2, '[g]');
        yline(a2, out.aySS_g, ':', 'Color', c.ok, 'Label', sprintf('%.2f g', out.aySS_g), 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
        legend(a2, 'Location', 'eastoutside');
        a3 = nexttile(tl); hold(a3, 'on'); grid(a3, 'on');
        plot(a3, t, L.beta_deg, 'Color', c.rear, 'LineWidth', 1.4, 'DisplayName', 'sideslip \beta');
        plot(a3, t, L.phi_deg, '--', 'Color', c.neutral, 'LineWidth', 1.2, 'DisplayName', 'roll \phi');
        ylabel(a3, '[deg]'); legend(a3, 'Location', 'eastoutside');
        a4 = utilTile(tl, t, L, c); xlabel(a4, 'time [s]');
        linkaxes([a0 a1 a2 a3 a4], 'x'); xlim(a0, [t(1) t(end)]);
        H = struct('axes', [a0 a1 a2 a3 a4]);
    case 'slalom'
        if isempty(tl), tl = tiledlayout(parent, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact'); else, tl.GridSize = [3 2]; end
        ap = nexttile(tl, 1, [3 1]); hold(ap, 'on'); grid(ap, 'on'); axis(ap, 'equal');
        p = L.man.path;
        plot(ap, p.x, p.y, ':', 'Color', c.neutral, 'LineWidth', 1, 'DisplayName', 'target line');
        plot(ap, L.X, L.Y, '-', 'Color', c.front, 'LineWidth', 1.8, 'DisplayName', 'car path (CG)');
        cones = L.cones;
        plot(ap, cones(:, 2), cones(:, 3), '^', 'MarkerSize', 9, 'MarkerFaceColor', c.warn, 'MarkerEdgeColor', 'k', 'DisplayName', 'cones');
        xlabel(ap, 'x [m]'); ylabel(ap, 'y [m]'); legend(ap, 'Location', 'southoutside', 'Orientation', 'horizontal');
        title(ap, sprintf('Slalom %.2f m at %.0f km/h: %s', out.spacing_m, out.V*3.6, out.verdict), 'FontWeight', 'normal');
        a1 = nexttile(tl, 2); hold(a1, 'on'); grid(a1, 'on');
        plot(a1, t, L.delta_deg, 'Color', c.neutral, 'LineWidth', 1.3, 'DisplayName', 'steer [deg]');
        plot(a1, t, rad2deg(L.r) / 10, 'Color', c.front, 'LineWidth', 1.5, 'DisplayName', 'yaw rate [deg/s] / 10');
        yline(a1, out.rackSteerLimit_deg, '--', 'Color', c.warn, 'Label', 'rack limit', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
        yline(a1, -out.rackSteerLimit_deg, '--', 'Color', c.warn, 'HandleVisibility', 'off');
        ylabel(a1, 'deg'); legend(a1, 'Location', 'eastoutside');
        title(a1, sprintf('yaw-rate lag %.0f deg at %.2f Hz, peak steer %.1f deg', out.yawPhaseLag_deg, out.slalomFreq_Hz, out.steerPeak_deg), 'FontWeight', 'normal');
        a2 = nexttile(tl, 4); hold(a2, 'on'); grid(a2, 'on');
        plot(a2, t, L.beta_deg, 'Color', c.rear, 'LineWidth', 1.4, 'DisplayName', 'sideslip \beta [deg]');
        plot(a2, t, L.phi_deg, '--', 'Color', c.neutral, 'LineWidth', 1.2, 'DisplayName', 'roll \phi [deg]');
        plot(a2, t, L.ay / M.g, '-', 'Color', c.ok, 'LineWidth', 1.2, 'DisplayName', 'a_y [g]');
        ylabel(a2, 'deg / g'); legend(a2, 'Location', 'eastoutside');
        title(a2, sprintf('peak sideslip %.1f deg, growth x%.2f gate to gate', out.betaPeak_deg, out.betaGrowth), 'FontWeight', 'normal');
        a3 = nexttile(tl, 6); a3 = utilTile(a3, t, L, c); xlabel(a3, 'time [s]');
        linkaxes([a1 a2 a3], 'x'); xlim(a1, [t(1) t(end)]);
        H = struct('axes', [ap a1 a2 a3]);
    case 'trail'
        if isempty(tl), tl = tiledlayout(parent, 6, 1, 'TileSpacing', 'tight', 'Padding', 'compact'); else, tl.GridSize = [6 1]; end
        s = L.s; sTI = L.turnIn_s; sAE = L.arcEnd_s;
        w = s >= sTI - 30 & s <= sAE + 5;
        a1 = nexttile(tl); hold(a1, 'on'); grid(a1, 'on');
        plot(a1, s(w), L.V(w)*3.6, 'Color', c.front, 'LineWidth', 1.6, 'DisplayName', 'V'); plot(a1, s(w), L.Vt(w)*3.6, ':', 'Color', c.neutral, 'LineWidth', 1.2, 'DisplayName', 'target');
        ylabel(a1, 'V [km/h]'); legend(a1, 'Location', 'eastoutside');
        title(a1, sprintf('Corner entry R = %.0f m (braking %.1f m late): %s', out.R, out.lateBrake_m, out.verdict), 'FontWeight', 'normal');
        a2 = nexttile(tl); hold(a2, 'on'); grid(a2, 'on');
        plot(a2, s(w), L.ax(w)/M.g, 'Color', c.rear, 'LineWidth', 1.3, 'DisplayName', 'long g'); plot(a2, s(w), L.ay(w)/M.g, 'Color', c.ok, 'LineWidth', 1.3, 'DisplayName', 'lat g');
        ylabel(a2, '[g]'); legend(a2, 'Location', 'eastoutside');
        a3 = nexttile(tl); hold(a3, 'on'); grid(a3, 'on');
        area(a3, s(w), L.brake(w), 'FaceColor', c.warn, 'FaceAlpha', 0.5, 'EdgeColor', 'none', 'DisplayName', 'brake');
        area(a3, s(w), L.throttle(w), 'FaceColor', c.ok, 'FaceAlpha', 0.5, 'EdgeColor', 'none', 'DisplayName', 'throttle');
        ylabel(a3, 'pedal'); ylim(a3, [0 1]); legend(a3, 'Location', 'eastoutside');
        a4 = nexttile(tl); hold(a4, 'on'); grid(a4, 'on');
        plot(a4, s(w), rad2deg(L.r(w)) / 10, 'Color', c.front, 'LineWidth', 1.4, 'DisplayName', 'yaw rate [deg/s] / 10');
        yline(a4, out.rSS_degps / 10, ':', 'Color', c.front, 'Label', 'V/R', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
        plot(a4, s(w), L.beta_deg(w), 'Color', c.rear, 'LineWidth', 1.4, 'DisplayName', 'sideslip \beta [deg]');
        ylabel(a4, 'deg'); legend(a4, 'Location', 'eastoutside');
        title(a4, sprintf('yaw-rate overshoot %.0f %%, peak sideslip %.1f deg, %.1f m of braking overlap', out.rOvershoot_pct, out.betaPeak_deg, out.overlapDist_m), 'FontWeight', 'normal');
        a5 = nexttile(tl); hold(a5, 'on'); grid(a5, 'on');
        nm = {'FL', 'FR', 'RL', 'RR'}; cols = {c.front, c.front, c.rear, c.rear}; ls = {'-', '--', '-', '--'};
        for i = 1:4, plot(a5, s(w), L.Fz(i, w), ls{i}, 'Color', cols{i}, 'LineWidth', 1.2, 'DisplayName', nm{i}); end
        ylabel(a5, 'F_z [N]'); legend(a5, 'Location', 'eastoutside');
        a6 = nexttile(tl); a6 = utilTile(a6, s(w), L, c, w); xlabel(a6, 'distance [m]');
        for a = [a1 a2 a3 a4 a5 a6]
            xline(a, sTI, '-', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off'); xline(a, sAE, '-', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
        end
        xline(a1, sTI, '-', 'Color', [0.5 0.5 0.5], 'Label', 'turn-in', 'HandleVisibility', 'off');
        linkaxes([a1 a2 a3 a4 a5 a6], 'x'); xlim(a1, [max(s(1), sTI - 30) sAE + 5]);
        H = struct('axes', [a1 a2 a3 a4 a5 a6]);
    otherwise
        error('vizManeuver:kind', 'kind must be step, slalom or trail');
end
end

function ax = utilTile(tlOrAx, x, L, c, w)
if nargin < 5, w = true(size(L.t)); end
if isa(tlOrAx, 'matlab.graphics.layout.TiledChartLayout'), ax = nexttile(tlOrAx); else, ax = tlOrAx; end
hold(ax, 'on'); grid(ax, 'on');
plot(ax, x, L.utilFront(w), 'Color', c.front, 'LineWidth', 1.4, 'DisplayName', 'front axle');
plot(ax, x, L.utilRear(w), 'Color', c.rear, 'LineWidth', 1.4, 'DisplayName', 'rear axle');
yline(ax, 1, '--', 'Color', c.warn, 'Label', 'grip limit', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
ylabel(ax, 'tyre utilisation'); ylim(ax, [0 1.3]); legend(ax, 'Location', 'eastoutside');
end
