function animate_lap(track, res, ~, save_path, opts)
%ANIMATE_LAP Render a video of the car completing one lap of `track` per
%the telemetry in `res` (the struct returned by sim/lap_sim.m), saved as
%an MPEG-4 video file.
%
%   animate_lap(track, res, veh, 'results/accel_anim.mp4')
%   animate_lap(track, res, veh, save_path, opts)
%
% opts.fps               : frames/sec (default 30)
% opts.target_duration_s : output video length regardless of the actual
%                          simulated lap time -- long laps (Endurance)
%                          are sped up, short ones (Acceleration) slowed
%                          down, so every clip is a similar, watchable
%                          length (default 15 s)
% opts.title_str         : plot title (default: track.event if present,
%                          else 'Lap')
% opts.car_scale         : the plotted car icon is drawn car_scale times
%                          real size so it's visible against a
%                          hundreds-of-meters track (default 4; the icon
%                          is cosmetic only, it does not represent the
%                          car's real footprint)
%
% The left panel shows the track (left/right edges) with the centerline
% colored by achieved speed (a static heat-map built once from `res`)
% and an animated car icon + short motion trail. The top-right panel is
% a speed-vs-time trace with a moving marker; the bottom-right is a
% live G-G scatter. A text HUD reports time/speed/gear/RPM/throttle/brake.

if nargin < 5, opts = struct(); end
if ~isfield(opts, 'fps'),               opts.fps = 30; end
if ~isfield(opts, 'target_duration_s'), opts.target_duration_s = 15; end
if ~isfield(opts, 'car_scale'),         opts.car_scale = 4; end
if ~isfield(opts, 'title_str')
    if isfield(track, 'event'), opts.title_str = track.event; else, opts.title_str = 'Lap'; end
end

n_frames = max(round(opts.fps * opts.target_duration_s), 2);
t_frames = linspace(0, res.t(end), n_frames);   % whole run incl. any untimed staging (res.lap_time excludes it)

%% --- Interpolate scalar telemetry at each animation frame's time ---
V_at_t    = interp1(res.t, res.V,        t_frames, 'linear', 'extrap');
latg_at_t = interp1(res.t, res.lat_g,    t_frames, 'linear', 'extrap');
longg_at_t= interp1(res.t, res.long_g,   t_frames, 'linear', 'extrap');
thr_at_t  = interp1(res.t, res.throttle, t_frames, 'linear', 'extrap');
brk_at_t  = interp1(res.t, res.brake,    t_frames, 'linear', 'extrap');
rpm_at_t  = interp1(res.t, res.rpm,      t_frames, 'linear', 'extrap');
gear_at_t = round(interp1(res.t, res.gear, t_frames, 'nearest', 'extrap'));
s_at_t    = interp1(res.t, res.s,        t_frames, 'linear', 'extrap');

%% --- Position/heading at each frame via circular arc-length lookup ---
s_track = track.s;
if track.closed
    s_wrap = mod(s_at_t, track.length);
else
    s_wrap = min(max(s_at_t, s_track(1)), s_track(end));
end
x_at_t = interp1_circ(s_track, track.x, s_wrap, track.closed, track.length);
y_at_t = interp1_circ(s_track, track.y, s_wrap, track.closed, track.length);
h_at_t = interp1_circ_angle(s_track, track.heading, s_wrap, track.closed, track.length);

%% --- Figure / axes setup (created once; graphics objects updated per frame) ---
fig = figure('Color', 'w', 'Position', [100 100 1150 680]);

ax1 = subplot(2, 2, [1 3]);
hold(ax1, 'on'); axis(ax1, 'equal'); grid(ax1, 'on');
if isfield(track, 'width') && ~isempty(track.width), w = track.width; else, w = 3.5; end
xw = track.x; yw = track.y; hwv = track.heading;
% See plot_track.m: only draw the wrap-around closing edge if the track's
% plotted (x,y) actually returns near the start -- guaranteed for a
% smooth spline track, NOT guaranteed for a hand-authored segment list
% (tracks_fsae.m), which only closes in distance/curvature.
if track.closed && hypot(xw(1)-xw(end), yw(1)-yw(end)) < 3*w
    xw = [xw, xw(1)]; yw = [yw, yw(1)]; hwv = [hwv, hwv(1)];
end
nx = -sin(hwv); ny = cos(hwv);
plot(ax1, xw+(w/2)*nx, yw+(w/2)*ny, 'k-');
plot(ax1, xw-(w/2)*nx, yw-(w/2)*ny, 'k-');
scatter(ax1, track.x, track.y, 14, res.V*3.6, 'filled');
cb = colorbar(ax1); cb.Label.String = 'Speed [km/h]';
colormap(ax1, 'turbo');
title(ax1, opts.title_str);
xlabel(ax1, 'X [m]'); ylabel(ax1, 'Y [m]');

trail_n = max(round(1.0 * opts.fps), 2);   % ~1 s fading motion trail
trail_line = plot(ax1, nan(1,trail_n), nan(1,trail_n), '-', 'Color', [0.1 0.1 0.1], 'LineWidth', 2);

car_len = 1.6 * opts.car_scale;
car_wid = 0.9 * opts.car_scale;
car_local = [car_len/2, 0; -car_len/2, car_wid/2; -car_len/2, -car_wid/2];
car_patch = patch(ax1, 'Vertices', car_local, 'Faces', [1 2 3], ...
    'FaceColor', [0.85 0.1 0.1], 'EdgeColor', 'k', 'LineWidth', 1);

ax2 = subplot(2, 2, 2);
hold(ax2, 'on'); grid(ax2, 'on');
plot(ax2, res.t, res.V*3.6, 'Color', [0.6 0.6 0.6]);
speed_marker = plot(ax2, t_frames(1), V_at_t(1)*3.6, 'ro', 'MarkerFaceColor', 'r');
xlabel(ax2, 'Time [s]'); ylabel(ax2, 'Speed [km/h]');
title(ax2, 'Speed');

ax3 = subplot(2, 2, 4);
hold(ax3, 'on'); grid(ax3, 'on'); axis(ax3, 'equal');
gmax = max(1.2*max(abs([res.lat_g, res.long_g])), 1);
theta_c = linspace(0, 2*pi, 100);
plot(ax3, gmax*cos(theta_c), gmax*sin(theta_c), 'Color', [0.8 0.8 0.8]);
gg_trail = animatedline(ax3, 'Color', [0.2 0.6 0.2], 'LineStyle', 'none', 'Marker', '.');
gg_marker = plot(ax3, latg_at_t(1), longg_at_t(1), 'ro', 'MarkerFaceColor', 'r');
xlabel(ax3, 'Lateral g'); ylabel(ax3, 'Longitudinal g');
title(ax3, 'G-G');
xlim(ax3, [-gmax gmax]); ylim(ax3, [-gmax gmax]);

hud = annotation('textbox', [0.02 0.955 0.6 0.04], 'EdgeColor', 'none', ...
    'FontSize', 10, 'FontWeight', 'bold', 'Interpreter', 'none');

%% --- Video writer ---
vw = VideoWriter(save_path, 'MPEG-4');
vw.FrameRate = opts.fps;
vw.Quality = 90;
open(vw);

xbuf = nan(1, trail_n);
ybuf = nan(1, trail_n);

for k = 1:n_frames
    theta = h_at_t(k);
    Rm = [cos(theta), -sin(theta); sin(theta), cos(theta)];
    verts = (Rm * car_local')' + [x_at_t(k), y_at_t(k)];
    set(car_patch, 'Vertices', verts);

    xbuf = [xbuf(2:end), x_at_t(k)];
    ybuf = [ybuf(2:end), y_at_t(k)];
    set(trail_line, 'XData', xbuf, 'YData', ybuf);

    set(speed_marker, 'XData', t_frames(k), 'YData', V_at_t(k)*3.6);
    addpoints(gg_trail, latg_at_t(k), longg_at_t(k));
    set(gg_marker, 'XData', latg_at_t(k), 'YData', longg_at_t(k));

    hud.String = sprintf('t=%.2fs   V=%.1f km/h   Gear=%d   RPM=%.0f   Throttle=%.0f%%   Brake=%.0f%%', ...
        t_frames(k), V_at_t(k)*3.6, gear_at_t(k), rpm_at_t(k), thr_at_t(k)*100, brk_at_t(k)*100);

    drawnow limitrate;
    frame = getframe(fig);
    writeVideo(vw, frame);
end

close(vw);
close(fig);

fprintf('Saved animation: %s (%d frames, %.1f s @ %d fps; simulated lap time %.2f s)\n', ...
    save_path, n_frames, opts.target_duration_s, opts.fps, res.lap_time);

end

function v = interp1_circ(s, y, sq, closed, L)
%INTERP1_CIRC Arc-length interpolation of a per-node signal that wraps
% around a closed track (appends the node-1 value at s=L before
% interpolating); a plain interp1 otherwise.
if closed
    s_ext = [s, L];
    y_ext = [y, y(1)];
    v = interp1(s_ext, y_ext, sq, 'linear', 'extrap');
else
    v = interp1(s, y, sq, 'linear', 'extrap');
end
end

function v = interp1_circ_angle(s, h, sq, closed, L)
%INTERP1_CIRC_ANGLE Like interp1_circ but for an angular signal (heading):
% interpolates cos/sin separately so wraparound (e.g. +179 deg to -179
% deg) doesn't average through the wrong direction.
c  = interp1_circ(s, cos(h), sq, closed, L);
si = interp1_circ(s, sin(h), sq, closed, L);
v  = atan2(si, c);
end
