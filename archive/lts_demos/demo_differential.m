%DEMO_DIFFERENTIAL Compares open vs. locked vs. limited-slip differential
%on a procedural Autocross track's lap time and corner-exit acceleration
%-- the diff only matters when the car is cornering AND accelerating at
%the same time (corner exit), so this is where to look for its effect.
%
% NOTE ON TRACK CHOICE: the diff's effect on lap time scales with how
% TIGHT the corners are (tighter corners -> more lateral load transfer ->
% bigger grip mismatch between the inside/outside driven wheel) and with
% how much of the total lateral load transfer the rear axle carries (a
% more rear-biased LLTD_front unloads the inside rear wheel more). On a
% fast, flowing track (gentle corners) the difference can be under 0.1%
% -- genuinely small, not a bug, because the tires rarely see a large
% inside/outside grip split there. This demo deliberately uses a TIGHT,
% technical layout (small min_radius_m, many corners) to make the effect
% visible; try tracks_fsae().skidpad or a flowing high-speed layout to
% see how small it gets on the other end.
%
% Run `setup_paths` first.

clear; clc; close all;

track = generate_procedural_track('autocross', struct('seed', 55, ...
    'n_waypoints', 16, 'radius_jitter_frac', 0.5, 'angle_jitter_frac', 0.6, ...
    'min_radius_m', 4.5, 'target_length_m', 600));

diff_configs = {'open', 1.0; 'lsd', 3.0; 'locked', Inf};
n = size(diff_configs, 1);
lap_times = zeros(1, n);
labels = cell(1, n);

fprintf('%-10s %-10s\n', 'Diff', 'Lap time [s]');
for i = 1:n
    veh = build_vehicle();
    veh.driveline.diff_type = diff_configs{i, 1};
    veh.driveline.diff_torque_bias_ratio = diff_configs{i, 2};
    ggv = build_ggv(veh, 0:0.25:45);
    res = lap_sim(track, veh, ggv, 3);
    lap_times(i) = res.lap_time;
    labels{i} = upper(diff_configs{i, 1});
    fprintf('%-10s %-10.3f\n', labels{i}, lap_times(i));
    if i == 2, res_lsd = res; end % keep the LSD run's telemetry for the throttle plot
end

fprintf('\nOpen -> LSD:    %.3f s (%.2f%%)\n', lap_times(1)-lap_times(2), 100*(lap_times(1)-lap_times(2))/lap_times(1));
fprintf('LSD  -> Locked: %.3f s (%.2f%%)\n', lap_times(2)-lap_times(3), 100*(lap_times(2)-lap_times(3))/lap_times(2));

fig = figure('Color', 'w', 'Position', [100 100 700 400]);
bar(categorical(labels, labels), lap_times);
ylim([min(lap_times)*0.995, max(lap_times)*1.005]);
ylabel('Lap time [s]'); grid on;
title(sprintf('Differential type vs. Autocross lap time (technical layout, %.0f m)', track.length));

outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
exportgraphics(fig, fullfile(outdir, 'demo_differential.png'), 'Resolution', 150);
fprintf('\nSaved plot to results/demo_differential.png\n');
