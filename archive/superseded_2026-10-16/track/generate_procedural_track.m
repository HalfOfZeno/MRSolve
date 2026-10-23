function track = generate_procedural_track(event, opts)
%GENERATE_PROCEDURAL_TRACK Procedurally generate a closed-loop circuit
%approximating the FSAE Autocross/Endurance dynamic-event envelope, for
%exercising the lap sim on novel track shapes without hand-authoring a
%segment list.
%
%   track = generate_procedural_track('autocross')
%   track = generate_procedural_track('autocross', opts)
%   track = generate_procedural_track('endurance', struct('seed', 42))
%
% Skidpad and Acceleration are NOT supported here -- both have an exact
% rule-mandated geometry (skidpad: two tangent circles of fixed diameter;
% acceleration: a straight of fixed length), so "regenerating" them would
% just violate the rules. Use track/tracks_fsae.m for those.
%
% opts: see track_gen_params_default.m for every field and its default.
%
% Method: scatter n_waypoints around a circle of radius
% target_length_m/(2*pi) with random radial + angular jitter, fit a
% smooth CLOSED Catmull-Rom spline through them (guarantees the plotted
% track visually closes -- no gap at the start/finish line), resample
% the spline at uniform arc-length spacing (ds_mesh), then derive
% node-to-node curvature directly from the resampled points (circular
% finite difference of heading), lightly smoothed and hard-clamped to
% min_radius_m for physical sanity.
%
% Returns a track struct with the SAME fields lap_sim.m/apex_speeds.m/
% etc. already expect from build_track.m (s, kappa, ds, closed, length,
% x, y, heading), plus track.width (for plotting) and track.gen_opts
% (the fully-resolved options, including the seed actually used, so any
% generated track can be reproduced exactly later).

if nargin < 2, opts = struct(); end

ev = lower(event);
if any(strcmp(ev, {'skidpad', 'accel', 'acceleration'}))
    error('generate_procedural_track:fixedGeometry', ...
        ['%s has an exact rule-mandated geometry (see track/tracks_fsae.m) -- ' ...
         'procedural generation only applies to Autocross/Endurance, whose ' ...
         'real competition layouts are not published (only an envelope is ' ...
         'specified in the rules).'], event);
end

opts = track_gen_params_default(ev, opts);
if isempty(opts.seed)
    opts.seed = randi(2^31 - 1);
end
rngSaved = rng;                         % restore the caller's RNG state on exit
rngCleanup = onCleanup(@() rng(rngSaved));   % (review R2 nit: seeding changed global state)
rng(opts.seed, 'twister');              % explicit generator: also works if the caller left MATLAB's legacy rand('state') generator active

%% --- 1. Scatter waypoints around a loop, with jitter ---
n = opts.n_waypoints;
R_base = opts.target_length_m / (2*pi);

dtheta_nom  = 2*pi/n;
base_theta  = (0:n-1) * dtheta_nom;
theta       = base_theta + opts.angle_jitter_frac * dtheta_nom * (rand(1,n) - 0.5);
theta       = sort(mod(theta, 2*pi));

R    = R_base * (1 + opts.radius_jitter_frac * (2*rand(1,n) - 1));
wp_x = R .* cos(theta);
wp_y = R .* sin(theta);

%% --- 2. Smooth closed spline through the waypoints, with derivatives ---
% Curvature is taken ANALYTICALLY from the spline derivatives (CHANGED
% 2026-09-24, independent review R3-L2): it used to be finite-differenced
% from a polyline sampled every ~7 m, which put spikes at the samples and
% made lap time drift +1.4% between a 1.0 and a 0.1 m mesh.
sps = max(opts.samples_per_seg, 64);                 % dense parameter sampling (cheap, vectorised)
[dense_x, dense_y, ddx1, ddy1, ddx2, ddy2] = catmull_rom_closed(wp_x, wp_y, sps);
speed_d = hypot(ddx1, ddy1);
kappa_d = (ddx1 .* ddy2 - ddy1 .* ddx2) ./ max(speed_d, eps).^3;
head_d  = unwrap(atan2(ddy1, ddx1));

%% --- 3. Resample at uniform arc-length spacing (ds_mesh) ---
% arc length by trapezoidal integration of |r'| over the parameter
dt = 1 / sps;
speed_c = [speed_d, speed_d(1)];
s_dense = [0, cumsum(0.5 * (speed_c(1:end-1) + speed_c(2:end)) * dt)];
total_len = s_dense(end);

N = max(round(total_len / opts.ds_mesh), 16);
s_uniform = (0:N-1) * (total_len / N);               % N nodes; node N wraps back to node 1

per = @(v) [v, v(1)];
x = interp1(s_dense, per(dense_x), s_uniform, 'linear');
y = interp1(s_dense, per(dense_y), s_uniform, 'linear');
kappa_raw = interp1(s_dense, per(kappa_d), s_uniform, 'linear');
edge_heading = interp1(s_dense, [head_d, head_d(1) + 2*pi*round((head_d(end) - head_d(1)) / (2*pi))], s_uniform, 'linear');
ds = [diff(s_uniform), total_len - s_uniform(end)];

%% --- 4. Light curvature smoothing and the physical radius floor ---
w_pts = max(round(opts.smoothing_window_m / mean(ds)), 1);
kappa_smooth = circular_movmean(kappa_raw, w_pts);

kappa_max = 1 / opts.min_radius_m;
kappa = max(min(kappa_smooth, kappa_max), -kappa_max);

%% --- 5. Assemble the track struct (same schema as build_track.m) ---
track = struct();
track.s       = s_uniform;
track.kappa   = kappa;
track.ds      = ds;
track.closed  = true;
track.length  = sum(ds);
track.x       = x;
track.y       = y;
track.heading = edge_heading;
track.width   = opts.width_m;
track.gen_opts = opts;
track.event   = event;

end
