%DEMO_SENSITIVITY Tornado-chart sensitivity sweep across 11 commonly-
%debated FSAE design parameters (mass, CG height, weight distribution,
%roll-stiffness split, tire grip, aero, brake bias, differential) on a
%representative Autocross track -- answers "which of these is actually
%worth the engineering time this season?"
%
% Uses a moderately technical (not flat-out, not autocross-tight)
% procedural track so that BOTH cornering-sensitive parameters
% (LLTD_front, tire muy0, CL) and straight-line-sensitive parameters
% (mass, CD, differential) get a fair chance to show up -- an
% all-straights or all-hairpins track would artificially zero out half
% this list. n_loops is kept at 1 here (vs. the usual 3) purely to keep
% the 23 total lap_sim calls (1 baseline + 11 params x 2 perturbations)
% fast; bump it back up for a final report-quality sweep.
%
%
% NOTE (updated 2026-09-22): 'Brake bias front' now legitimately moves
% the number -- sim/build_ggv.m's braking loop was extended to cap
% achievable braking force by whichever axle (front or rear) reaches its
% own tire-grip limit first under this FIXED proportioning ratio, rather
% than assuming an idealized bias that always matches both axles
% simultaneously. Its impact will still be SMALL relative to mass/tire-mu
% on many tracks, because 0.62 happens to be close to a typical CBR600RR
% -FSAE-car ideal split -- check ggv.brake_binding_front (from
% build_ggv.m) to see which axle is actually the limiter at race speeds,
% and re-run this sweep after changing brake_bias_front to see how far
% off-ideal moves the lap time.
%
% Run `setup_paths` first.

clear; clc; close all;

track = generate_procedural_track('autocross', struct('seed', 7, ...
    'n_waypoints', 14, 'radius_jitter_frac', 0.35, 'angle_jitter_frac', 0.4, ...
    'min_radius_m', 6, 'target_length_m', 700));

params = struct('name', {}, 'field', {}, 'delta_frac', {}, 'delta_abs', {});

params(end+1) = struct('name', 'Car mass (kg)',               'field', 'mass_car',                       'delta_frac', 0.10, 'delta_abs', []);
params(end+1) = struct('name', 'CG height (m)',               'field', 'cg_height',                      'delta_frac', 0.15, 'delta_abs', []);
params(end+1) = struct('name', 'Weight dist. front (%)',      'field', 'weight_dist_front',               'delta_frac', [],   'delta_abs', 0.03);
params(end+1) = struct('name', 'LLTD front (roll split)',     'field', 'LLTD_front',                      'delta_frac', [],   'delta_abs', 0.10);
params(end+1) = struct('name', 'Wheelbase (m)',                'field', 'wheelbase',                      'delta_frac', 0.05, 'delta_abs', []);
params(end+1) = struct('name', 'Tire peak lateral mu',        'field', 'tire.muy0',                       'delta_frac', 0.08, 'delta_abs', []);
params(end+1) = struct('name', 'Tire peak longitudinal mu',   'field', 'tire.mux0',                       'delta_frac', 0.08, 'delta_abs', []);
params(end+1) = struct('name', 'Aero downforce C_L',          'field', 'aero.CL',                         'delta_frac', 0.20, 'delta_abs', []);
params(end+1) = struct('name', 'Aero drag C_D',                'field', 'aero.CD',                        'delta_frac', 0.15, 'delta_abs', []);
params(end+1) = struct('name', 'Brake bias front (%)',        'field', 'brake_bias_front',                'delta_frac', [],   'delta_abs', 0.05);
params(end+1) = struct('name', 'Diff torque bias ratio',      'field', 'driveline.diff_torque_bias_ratio','delta_frac', 0.33, 'delta_abs', []);

opts = struct('n_loops', 1, 'verbose', true);
[results, t_base] = sensitivity_sweep(track, params, opts);

fprintf('\n=== Ranked by impact (baseline = %.4f s) ===\n', t_base);
fprintf('%-28s %10s %10s %10s\n', 'Parameter', 'dt_low[s]', 'dt_high[s]', 'impact[s]');
for i = 1:numel(results)
    fprintf('%-28s %10.4f %10.4f %10.4f\n', results(i).name, results(i).dt_low, results(i).dt_high, results(i).impact);
end

outdir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(outdir, 'dir'), mkdir(outdir); end
plot_tornado(results, t_base, struct('save_path', fullfile(outdir, 'demo_sensitivity.png'), ...
    'title', sprintf('Sensitivity tornado chart -- Autocross, %.0f m (baseline %.3f s)', track.length, t_base)));
fprintf('\nSaved plot to results/demo_sensitivity.png\n');
