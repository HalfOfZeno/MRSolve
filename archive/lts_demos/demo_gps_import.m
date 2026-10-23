%DEMO_GPS_IMPORT Demonstrates import_gps_track.m end-to-end: turn a
%logged GPS trace into a simulate-able track, then run lap_sim on it.
%
% This demo does NOT bundle third-party GPS data into this repository.
% Two ways to use it:
%
%   (A) SYNTHETIC SMOKE TEST (default, runs standalone, no external data):
%       generate a known closed-loop shape, project it to lat/lon exactly
%       as if it came from a GPS receiver at a real-world location, add
%       realistic GPS position noise, and feed THAT back into
%       import_gps_track.m -- this validates the whole projection +
%       loop-closure + de-noising + curvature pipeline against a shape
%       whose true geometry we already know, which a real unlabeled trace
%       can't give you.
%
%   (B) REAL DATA: set use_real_file = true below and point
%       real_gps_file at a genuine logged GPS trace of an actual venue,
%       e.g. a team's own DAQ export, or the Toijala.txt sample referred
%       to in import_gps_track.m's header (download it yourself from
%       github.com/Rasori/GPS2curv -- deliberately not fetched
%       automatically here, see that file's header for why).
%
% Run `setup_paths` first.

clear; clc; close all;

use_real_file  = false;
real_gps_file  = '';   % e.g. 'C:\path\to\Toijala.txt', format 'lonlat'

if use_real_file
    if isempty(real_gps_file) || ~exist(real_gps_file, 'file')
        error('demo_gps_import:noFile', ...
            'Set real_gps_file to a real GPS log path before running with use_real_file = true.');
    end
    gps_source = real_gps_file;
    import_opts = struct('format', 'lonlat', 'width_m', 3.5);
else
    %% --- Build a synthetic "ground truth" closed-loop track (known shape) ---
    truth = generate_procedural_track('autocross', struct('seed', 42, ...
        'n_waypoints', 12, 'radius_jitter_frac', 0.3, 'angle_jitter_frac', 0.35, ...
        'min_radius_m', 6, 'target_length_m', 500));

    %% --- Project truth.x/truth.y (local ENU meters) to lat/lon, as if a
    %% GPS receiver had logged this exact path, anchored at an arbitrary
    %% real-world reference point (Michigan International Speedway
    %% paddock area, a real permanent FSAE competition venue -- used only
    %% as a plausible anchor coordinate, NOT as a claim that this shape is
    %% MIS's actual layout) ---
    lat0 = 42.06; lon0 = -84.24;
    R_earth = 6371000;
    lat_truth = lat0 + (truth.y / R_earth) * (180/pi);
    lon_truth = lon0 + (truth.x / (R_earth * cosd(lat0))) * (180/pi);

    %% --- Add realistic GPS position noise (~2 m std dev, typical
    %% consumer-grade GPS accuracy) and subsample (real loggers don't log
    %% at the procedural generator's dense uniform ds_mesh spacing) ---
    rng(7, 'twister');
    noise_std_m = 2.0;
    n_truth = numel(lat_truth);
    subsample_idx = 1:3:n_truth;   % ~1 fix every 3 m of the dense truth mesh
    lat_noisy = lat_truth(subsample_idx) + (noise_std_m/R_earth)*(180/pi) * randn(size(subsample_idx));
    lon_noisy = lon_truth(subsample_idx) + (noise_std_m/(R_earth*cosd(lat0)))*(180/pi) * randn(size(subsample_idx));

    %% --- Simulate an imperfect loop closure: the "driver" logs a few
    %% extra points past the start/finish line before stopping the logger
    %% (a very common real-world DAQ artifact) ---
    n_tail = 8;
    lat_noisy = [lat_noisy, lat_noisy(2:1+n_tail)];
    lon_noisy = [lon_noisy, lon_noisy(2:1+n_tail)];

    gps_source = [lon_noisy(:), lat_noisy(:)];   % Nx2, lon-lat order
    import_opts = struct('format', 'lonlat', 'width_m', truth.width, 'verbose', true);

    fprintf('Synthetic ground-truth track: length = %.1f m, %d nodes\n', truth.length, numel(truth.s));
    fprintf('Synthetic GPS trace: %d points, ~%.1f m spacing, %.1f m position noise (std)\n', ...
        numel(lat_noisy), truth.length/numel(subsample_idx), noise_std_m);
end

%% --- Import ---
[track, info] = import_gps_track(gps_source, import_opts);

fprintf('\n=== import_gps_track diagnostics ===\n');
disp(info);
fprintf('Imported track: length = %.1f m, %d nodes, closed = %d\n', ...
    track.length, numel(track.s), track.closed);

if ~use_real_file
    fprintf('\nGround truth length = %.1f m  vs.  imported length = %.1f m  (%.1f%% diff)\n', ...
        truth.length, track.length, 100*(track.length-truth.length)/truth.length);
end

%% --- Sanity checks: no NaN/Inf, curvature within the clamp, positive length ---
assert(all(isfinite(track.kappa)), 'NaN/Inf in imported curvature');
assert(all(isfinite(track.x)) && all(isfinite(track.y)), 'NaN/Inf in imported geometry');
assert(track.length > 0, 'Non-positive imported track length');
assert(max(abs(track.kappa)) <= 1/import_opts.width_m*1000, 'curvature absurdly large'); %#ok<*NASGU> % generous sanity bound, not the real clamp
fprintf('\nSanity checks passed (finite geometry/curvature, positive length).\n');

%% --- Plot: imported track (and, for the synthetic case, ground truth overlay) ---
figure('Color', 'w', 'Position', [100 100 800 700]);
plot(track.x, track.y, 'b-', 'LineWidth', 2); hold on; axis equal; grid on;
if ~use_real_file
    plot(truth.x, truth.y, 'g--', 'LineWidth', 1);
    plot(lon_noisy*0, lat_noisy*0, 'w'); % no-op, keeps legend indices stable if extended later
    legend('Imported (from noisy GPS)', 'Ground truth (synthetic)', 'Location', 'best');
else
    legend('Imported from real GPS log', 'Location', 'best');
end
xlabel('x [m]'); ylabel('y [m]');
title(sprintf('import\\_gps\\_track.m demo -- %.0f m, %d nodes', track.length, numel(track.s)));

outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
saveas(gcf, fullfile(outdir, 'demo_gps_import.png'));
fprintf('Saved plot to results/demo_gps_import.png\n');

%% --- Run the actual lap simulation on the imported track ---
veh = build_vehicle();
ggv = build_ggv(veh, 0:0.25:45);
res = lap_sim(track, veh, ggv, 3);

fprintf('\n=== lap_sim on GPS-imported track ===\n');
fprintf('Lap time: %.4f s  (track length %.1f m, avg speed %.1f m/s)\n', ...
    res.lap_time, track.length, track.length/res.lap_time);
fprintf('\ndemo_gps_import complete.\n');
