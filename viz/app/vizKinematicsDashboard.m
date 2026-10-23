function H = vizKinematicsDashboard(parent, derived, opts)
%VIZKINEMATICSDASHBOARD 2 x 4 tiled kinematics dashboard for both axles vs
% wheel travel, with the design target bands shaded and ride-height values
% annotated. parent = a uipanel/figure/tiledlayout container.
%
%   H = vizKinematicsDashboard(parent, car.derived)
%   H = vizKinematicsDashboard(parent, car.derived, struct('tiles', {{'camber','toe'}}))
%   tiles: camber, toe, caster, kpi, rc, scrub, trail, mr, damper
%   H.tl is the tiledlayout, H.ax(k) the axes, H.lines.front(k)/rear(k) the curves
%   (call vizKinematicsDashboard again or set XData/YData on H.lines to refresh).
c = vizColors();
if nargin < 3, opts = struct(); end
tiles = getfield_or(opts, 'tiles', {'camber', 'toe', 'caster', 'kpi', 'rc', 'scrub', 'mr', 'damper'});
TF = kinematicTargets('front'); TR = kinematicTargets('rear');
sF = derived.sweepFront; sR = derived.sweepRear;
xF = sF.wheelTravel; xR = sR.wheelTravel;
n = numel(tiles);
nc = min(4, n); nr = ceil(n / nc);
if isa(parent, 'matlab.graphics.layout.TiledChartLayout')
    tl = parent; tl.GridSize = [nr nc];
else
    tl = tiledlayout(parent, nr, nc, 'TileSpacing', 'compact', 'Padding', 'compact');
end
H = struct('tl', tl, 'ax', gobjects(1, n));
H.lines = struct('front', gobjects(1, n), 'rear', gobjects(1, n));
for k = 1:n
    ax = nexttile(tl, k); H.ax(k) = ax;
    hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
    switch tiles{k}
        case 'camber'
            yF = sF.camberDeg; yR = sR.camberDeg; ttl = 'Camber vs travel'; yl = 'camber [deg] (neg = top in)';
            bandNote = sprintf('gain target %.2f\\pm%.2f deg/mm', TF.camberGain_degPerMm, TF.camberGainTol_degPerMm);
        case 'toe'
            yF = sF.toeDeg; yR = sR.toeDeg; ttl = 'Toe (bump steer) vs travel'; yl = 'toe [deg] (pos = toe-out)';
            bandNote = sprintf('|slope| < %.2f deg/mm', TF.bumpSteerMax_degPerMm);
        case 'caster'
            yF = sF.casterDeg; yR = sR.casterDeg; ttl = 'Caster vs travel'; yl = 'caster [deg]';
            vizBand(ax, TF.caster_deg, 'y'); bandNote = sprintf('band %g-%g deg', TF.caster_deg);
        case 'kpi'
            yF = sF.kpiDeg; yR = sR.kpiDeg; ttl = 'Kingpin inclination vs travel'; yl = 'KPI [deg]';
            vizBand(ax, TF.kpi_deg, 'y'); bandNote = sprintf('band %g-%g deg', TF.kpi_deg);
        case 'rc'
            yF = sF.rcHeight; yR = sR.rcHeight; ttl = 'Roll-centre height vs travel'; yl = 'RC height [mm]';
            vizBand(ax, TF.rcHeight_mm, 'y', c.front); vizBand(ax, TR.rcHeight_mm, 'y', c.rear);
            bandNote = sprintf('F %g-%g, R %g-%g mm at ride', TF.rcHeight_mm, TR.rcHeight_mm);
        case 'scrub'
            yF = sF.scrubRadius; yR = sR.scrubRadius; ttl = 'Scrub radius vs travel'; yl = 'scrub [mm]';
            vizBand(ax, TF.scrub_mm, 'y'); bandNote = sprintf('|scrub| < %g mm', TF.scrub_mm(2));
        case 'mr'
            yF = sF.motionRatio; yR = sR.motionRatio; ttl = 'Motion ratio vs travel'; yl = 'd(damper)/d(wheel) [-]';
            vizBand(ax, -fliplr(TF.motionRatioAbs), 'y'); bandNote = sprintf('|MR| %g-%g, negative = compresses in bump', TF.motionRatioAbs);
        case 'trail'
            yF = sF.casterTrail; yR = sR.casterTrail; ttl = 'Mechanical trail vs travel'; yl = 'trail [mm] (pos = patch behind axis)';
            vizBand(ax, TF.trail_mm, 'y'); bandNote = sprintf('front band %g-%g mm, > 0 (8 Oct 2026 target)', TF.trail_mm);
        case 'damper'
            yF = sF.damperLength; yR = sR.damperLength; ttl = 'Damper length vs travel'; yl = 'length [mm]';
            bandNote = sprintf('usable travel F %.0f / R %.0f mm (shaded)', derived.strokeFront.usableTotalMm, derived.strokeRear.usableTotalMm);
        otherwise
            error('vizKinematicsDashboard:tile', 'Unknown tile ''%s''.', tiles{k});
    end
    H.lines.front(k) = plot(ax, xF, yF, '-', 'Color', c.front, 'LineWidth', 1.8, 'DisplayName', 'front');
    H.lines.rear(k)  = plot(ax, xR, yR, '-', 'Color', c.rear,  'LineWidth', 1.8, 'DisplayName', 'rear');
    xline(ax, 0, ':', 'Color', c.neutral, 'HandleVisibility', 'off');
    % stroke-limited usable travel window (V.3.1.1): the part of the curve the car can actually reach
    wF = [-derived.strokeFront.usableDroopMm, derived.strokeFront.usableBumpMm];
    wR = [-derived.strokeRear.usableDroopMm,  derived.strokeRear.usableBumpMm];
    xregion(ax, wF(1), wF(2), 'FaceColor', c.front, 'FaceAlpha', 0.06, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    xregion(ax, wR(1), wR(2), 'FaceColor', c.rear,  'FaceAlpha', 0.06, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    xlim(ax, [min(wF(1), wR(1)) - 20, max(wF(2), wR(2)) + 20]);
    iF = findClosestIndex(xF, 0); iR = findClosestIndex(xR, 0);
    plot(ax, xF(iF), yF(iF), 'o', 'Color', c.front, 'MarkerFaceColor', c.front, 'HandleVisibility', 'off');
    plot(ax, xR(iR), yR(iR), 'o', 'Color', c.rear,  'MarkerFaceColor', c.rear,  'HandleVisibility', 'off');
    title(ax, ttl, 'FontWeight', 'normal');
    subtitle(ax, sprintf('ride: F %.2f  R %.2f   (%s)', yF(iF), yR(iR), bandNote), 'FontSize', 8);
    ylabel(ax, yl); xlabel(ax, 'wheel travel [mm]  (+ bump)');
    if k == 1, legend(ax, 'Location', 'best'); end
end
end
