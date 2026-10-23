%DEMO_RACING_LINE Demonstrates the minimum-curvature racing-line optimizer
%by comparing lap time on a procedurally-generated Autocross track's raw
%CENTERLINE vs. its OPTIMIZED racing line -- the gap between the two is
%time available from line choice alone, with no change to the car.
%
% Run `setup_paths` first.

clear; clc; close all;

veh = build_vehicle();
ggv = build_ggv(veh, 0:0.25:45);

track = generate_procedural_track('autocross', struct('seed', 101));
fprintf('Track: %.0f m, width %.1f m\n\n', track.length, track.width);

res_center = lap_sim(track, veh, ggv, 3);
fprintf('Centerline lap time:       %.3f s (top speed %.1f km/h)\n', ...
    res_center.lap_time, res_center.top_speed*3.6);

opts = struct('verbose', true);
[track_opt, info] = optimize_racing_line(track, veh, opts);
res_opt = lap_sim(track_opt, veh, ggv, 3);
fprintf('Optimized racing line:     %.3f s (top speed %.1f km/h)\n', ...
    res_opt.lap_time, res_opt.top_speed*3.6);

dt = res_center.lap_time - res_opt.lap_time;
fprintf('\nImprovement from line choice alone: %.3f s (%.1f%%), max lateral offset %.2f m\n', ...
    dt, 100*dt/res_center.lap_time, info.max_offset_m);

%% --- Plot: track shape (top) + lateral offset profile (bottom) ---
% NOTE: on a full-lap plot the racing line's offset from centerline (well
% under 1 m) is invisible next to a track hundreds of meters across, so
% the SHAPE panel is mostly useful for orientation -- the OFFSET panel
% below it is where the actual line-choice behavior (which corners get
% straightened, by how much, and where the car uses the full track width)
% is actually visible.
fig = figure('Color', 'w', 'Position', [100 100 850 950]);

subplot(3, 1, [1 2]);
hold on; axis equal; grid on;

half_w = track.width/2;
normal_x = -sin(track.heading); normal_y = cos(track.heading);
left_x  = [track.x + half_w.*normal_x, track.x(1)+half_w*normal_x(1)];
left_y  = [track.y + half_w.*normal_y, track.y(1)+half_w*normal_y(1)];
right_x = [track.x - half_w.*normal_x, track.x(1)-half_w*normal_x(1)];
right_y = [track.y - half_w.*normal_y, track.y(1)-half_w*normal_y(1)];
plot(left_x, left_y, 'k-', 'LineWidth', 1);
plot(right_x, right_y, 'k-', 'LineWidth', 1);

plot([track.x, track.x(1)], [track.y, track.y(1)], 'c:', 'LineWidth', 1.5);
plot([track_opt.x, track_opt.x(1)], [track_opt.y, track_opt.y(1)], 'r-', 'LineWidth', 1.5);

legend({'Track edge', '', 'Centerline', 'Optimized racing line'}, 'Location', 'bestoutside');
title(sprintf('Racing line optimization -- Autocross (seed 101): %.3f s -> %.3f s (%.2f%% faster)', ...
    res_center.lap_time, res_opt.lap_time, 100*dt/res_center.lap_time));
xlabel('x [m]'); ylabel('y [m]');

subplot(3, 1, 3);
hold on; grid on;
yline(half_w, 'k--'); yline(-half_w, 'k--');
plot(track.s, track_opt.n_offset, 'r-', 'LineWidth', 1.5);
yline(0, 'Color', [0 0.7 0.7], 'LineStyle', ':', 'LineWidth', 1.5);
xlabel('Distance around lap, s [m]'); ylabel('Lateral offset n [m]');
title('Racing line offset from centerline (this is where the line choice actually happens)');
ylim([-half_w*1.15, half_w*1.15]);

outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
exportgraphics(fig, fullfile(outdir, 'demo_racing_line.png'), 'Resolution', 150);
fprintf('\nSaved plot to results/demo_racing_line.png\n');
