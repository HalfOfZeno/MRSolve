function H = vizTrackMap(ax, track, res, quantity)
%VIZTRACKMAP Track map coloured by a lap-sim quantity (one interpolated
% patch for the ribbon + one scatter for data tips showing distance/speed/g).
%   H = vizTrackMap(ax, track)                 plain layout (curvature-coloured)
%   H = vizTrackMap(ax, track, res, 'speed')   'speed' | 'throttle' | 'brake' |
%                                             'latg' | 'longg' | 'gear' | 'utilization'
if nargin < 3, res = []; end
if nargin < 4 || isempty(quantity), quantity = 'speed'; end
x = track.x(:); y = track.y(:);
if isempty(res)
    cdat = abs(track.kappa(:)); lab = '|curvature| [1/m]'; cmapName = 'parula';
else
    switch lower(quantity)
        case 'speed',       cdat = res.V(:) * 3.6;  lab = 'speed [km/h]';              cmapName = 'turbo';
        case 'throttle',    cdat = res.throttle(:); lab = 'throttle utilisation [-]';   cmapName = 'summer';
        case 'brake',       cdat = res.brake(:);    lab = 'brake utilisation [-]';      cmapName = 'autumn';
        case 'latg',        cdat = abs(res.lat_g(:)); lab = '|lateral g|';              cmapName = 'turbo';
        case 'longg',       cdat = res.long_g(:);   lab = 'longitudinal g';             cmapName = 'turbo';
        case 'gear',        cdat = res.gear(:);     lab = 'gear';                       cmapName = 'lines';
        case 'utilization'
            % how close the car is to its (V, ay) envelope: tyre-limited nodes ~1
            cdat = max([res.throttle(:), res.brake(:), abs(res.lat_g(:)) ./ max(interp1(res.V, res.V, res.V), eps) * 0], [], 2);
            cdat = max(cdat, abs(res.lat_g(:)) ./ max(abs(res.lat_g(:))));
            lab = 'grip utilisation [-]'; cmapName = 'hot';
        otherwise, error('vizTrackMap:quantity', 'Unknown quantity ''%s''.', quantity);
    end
end
if track.closed, x(end+1) = x(1); y(end+1) = y(1); cdat(end+1) = cdat(1); end
cla(ax); hold(ax, 'on');
H.path = patch(ax, [x; NaN], [y; NaN], [cdat; NaN], 'EdgeColor', 'interp', 'FaceColor', 'none', 'LineWidth', 5, 'PickableParts', 'none');
H.line = scatter(ax, x, y, 14, cdat, 'filled', 'MarkerFaceAlpha', 0.9);   % carries the data tips
colormap(ax, cmapName); cb = colorbar(ax); cb.Label.String = lab;
axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]');
H.start = plot(ax, x(1), y(1), 'o', 'MarkerSize', 9, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k');
text(ax, x(1), y(1), '  start', 'Color', [0.5 0.5 0.5], 'FontSize', 8);
if ~isempty(res)
    dt = H.line.DataTipTemplate;
    s = track.s(:); if track.closed, s(end+1) = track.length; end
    V = res.V(:) * 3.6; if track.closed, V(end+1) = V(1); end
    lg = res.lat_g(:); if track.closed, lg(end+1) = lg(1); end
    dt.DataTipRows(1).Label = 'x [m]'; dt.DataTipRows(2).Label = 'y [m]';
    dt.DataTipRows(3) = dataTipTextRow('s [m]', s);
    dt.DataTipRows(end+1) = dataTipTextRow('V [km/h]', V);
    dt.DataTipRows(end+1) = dataTipTextRow('lat g', lg);
    dt.DataTipRows(end+1) = dataTipTextRow(lab, [cdat(:)]);
    H.lapLabel = sprintf('%s  %.3f s  top %.1f km/h', quantity, res.lap_time, res.top_speed*3.6);
    title(ax, sprintf('%.3f s, %.0f m, top %.1f km/h', res.lap_time, res.length, res.top_speed*3.6), 'FontWeight', 'normal');
end
end
