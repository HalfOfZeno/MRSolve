function fig = plot_track(track, title_str, speed_kmh)
%PLOT_TRACK 2D plan-view plot of a track's centerline + left/right edges
%(offset by +-track.width/2, defaulting to 3.5 m if not present), with a
%start/finish marker and direction arrow. Works for any track struct with
%x/y/heading fields (build_track.m, tracks_fsae.m, or
%generate_procedural_track.m).
%
%   plot_track(track)
%   plot_track(track, 'Autocross')
%   plot_track(track, 'Autocross', res.V*3.6)   % color centerline by speed
%
% If speed_kmh (one value per track node, e.g. res.V*3.6 from lap_sim.m)
% is supplied, the centerline is drawn as a speed heat-map instead of a
% plain dashed line -- a quick way to see where a lap sim result is fast
% vs. slow around the whole circuit at a glance.

if nargin < 2 || isempty(title_str), title_str = 'Track'; end
if nargin < 3, speed_kmh = []; end

if isfield(track, 'width') && ~isempty(track.width)
    w = track.width;
else
    w = 3.5;
end

x = track.x; y = track.y; h = track.heading;
% Only draw the wrap-around closing segment if the track's (x,y) actually
% comes back near the start -- a smooth spline track (generate_procedural
% _track.m) always does, but a hand-authored segment list (tracks_fsae.m)
% is only guaranteed to close in DISTANCE/CURVATURE (which is all the
% point-mass physics needs), not necessarily in plotted position. Faking
% a straight "teleport" line across a large real gap would misrepresent
% the layout, so instead we just leave a visible gap and say so in the title.
gap_closes = false;
if track.closed
    closure_gap = hypot(x(1) - x(end), y(1) - y(end));
    gap_closes = closure_gap < 3 * w;
end
if gap_closes
    xw = [x, x(1)]; yw = [y, y(1)]; hw = [h, h(1)];
else
    xw = x; yw = y; hw = h;
end
nx = -sin(hw); ny = cos(hw);   % left-normal unit vector
xl = xw + (w/2)*nx; yl = yw + (w/2)*ny;
xr = xw - (w/2)*nx; yr = yw - (w/2)*ny;

fig = figure('Color', 'w');
hold on; axis equal; grid on;
plot(xl, yl, 'k-', 'LineWidth', 1);
plot(xr, yr, 'k-', 'LineWidth', 1);

if isempty(speed_kmh)
    plot(xw, yw, 'b--', 'LineWidth', 1);
else
    scatter(x, y, 18, speed_kmh, 'filled');
    cb = colorbar; cb.Label.String = 'Speed [km/h]';
    colormap(gca, 'turbo');
end

plot(x(1), y(1), 'gs', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
quiver(x(1), y(1), 15*cos(h(1)), 15*sin(h(1)), 0, 'g', 'LineWidth', 2, 'MaxHeadSize', 2);

xlabel('X [m]'); ylabel('Y [m]');
if track.closed && ~gap_closes
    title(sprintf('%s (length = %.0f m; plotted shape has a %.0f m start/finish gap -- illustrative segment layout, not a digitized closed loop)', ...
        title_str, track.length, closure_gap));
else
    title(sprintf('%s (length = %.0f m)', title_str, track.length));
end
if isempty(speed_kmh)
    legend({'Left edge', 'Right edge', 'Centerline', 'Start/Finish'}, 'Location', 'best');
else
    legend({'Left edge', 'Right edge'}, 'Location', 'best');
end

end
