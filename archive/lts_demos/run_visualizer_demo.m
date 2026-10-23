%RUN_VISUALIZER_DEMO Build the vehicle + GGV once, then for every FSAE
%dynamic event (Acceleration, Skidpad, Autocross, Endurance): run the lap
%sim, plot the track (speed heat-map), and render an animated video of
%the car lapping it. Finally, demonstrates procedural track generation --
%regenerating brand-new Autocross/Endurance circuits from parameters
%(and a chosen seed for reproducibility) and re-running the same
%pipeline on them.
%
% Run `setup_paths` first. Outputs land in results/ next to this script:
%   track_<event>.png, anim_<event>.mp4          -- the 4 fixed events
%   track_procedural_<event>_seed<N>.png/.mp4    -- regenerated circuits
%
% This is a companion to main_FSAE_LTS.m (which focuses on the numeric
% lap-time/telemetry outputs); this script focuses on the visual ones and
% is kept separate so a normal numeric run isn't slowed down by rendering
% several videos.

clear; clc; close all;

outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end

%% --- Vehicle + GGV (shared across every event, same as main_FSAE_LTS.m) ---
veh = build_vehicle();
V_grid = 0:0.25:45;
ggv = build_ggv(veh, V_grid);

tracks = tracks_fsae([], veh);

%% --- 1. The four fixed-geometry dynamic events ---
event_tracks = struct( ...
    'accel',              tracks.accel, ...
    'skidpad',            tracks.skidpad, ...
    'autocross_example',  tracks.autocross_example, ...
    'endurance_example',  tracks.endurance_example);

names  = fieldnames(event_tracks);
titles = struct('accel', 'Acceleration (D.9)', 'skidpad', 'Skidpad (D.10)', ...
    'autocross_example', 'Autocross (D.11, illustrative)', ...
    'endurance_example',  'Endurance (D.12, illustrative)');

for i = 1:numel(names)
    ev = names{i};
    trk = event_tracks.(ev);
    trk.event = titles.(ev);

    res = lap_sim(trk, veh, ggv, 3);
    fprintf('[%s] lap time = %.3f s, top speed = %.1f km/h\n', titles.(ev), res.lap_time, max(res.V)*3.6);

    fig = plot_track(trk, titles.(ev), res.V*3.6);
    exportgraphics(fig, fullfile(outdir, sprintf('track_%s.png', ev)), 'Resolution', 150);
    close(fig);

    anim_opts = struct('target_duration_s', 12, 'fps', 30, 'title_str', titles.(ev));
    animate_lap(trk, res, veh, fullfile(outdir, sprintf('anim_%s.mp4', ev)), anim_opts);
end

%% --- 2. Procedural regeneration demo: two fresh Autocross layouts, two seeds ---
for seed = [101, 202]
    trk = generate_procedural_track('autocross', struct('seed', seed));
    trk.event = sprintf('Autocross (procedural, seed %d)', seed);

    res = lap_sim(trk, veh, ggv, 3);
    fprintf('[%s] length = %.0f m, lap time = %.3f s, top speed = %.1f km/h\n', ...
        trk.event, trk.length, res.lap_time, max(res.V)*3.6);

    fig = plot_track(trk, trk.event, res.V*3.6);
    exportgraphics(fig, fullfile(outdir, sprintf('track_procedural_autocross_seed%d.png', seed)), 'Resolution', 150);
    close(fig);

    anim_opts = struct('target_duration_s', 12, 'fps', 30, 'title_str', trk.event);
    animate_lap(trk, res, veh, fullfile(outdir, sprintf('anim_procedural_autocross_seed%d.mp4', seed)), anim_opts);
end

%% --- 3. Procedural regeneration demo: a tighter, more technical Endurance layout ---
tight_opts = struct('seed', 7, 'n_waypoints', 18, 'min_radius_m', 4.5, ...
    'radius_jitter_frac', 0.5, 'target_length_m', 1500);
trk = generate_procedural_track('endurance', tight_opts);
trk.event = 'Endurance (procedural, tighter/technical, seed 7)';

res = lap_sim(trk, veh, ggv, 3);
fprintf('[%s] length = %.0f m, lap time = %.3f s, top speed = %.1f km/h\n', ...
    trk.event, trk.length, res.lap_time, max(res.V)*3.6);

fig = plot_track(trk, trk.event, res.V*3.6);
exportgraphics(fig, fullfile(outdir, 'track_procedural_endurance_tight_seed7.png'), 'Resolution', 150);
close(fig);

anim_opts = struct('target_duration_s', 12, 'fps', 30, 'title_str', trk.event);
animate_lap(trk, res, veh, fullfile(outdir, 'anim_procedural_endurance_tight_seed7.mp4'), anim_opts);

fprintf('\nAll visualizer outputs saved under: %s\n', outdir);
