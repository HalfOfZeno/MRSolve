function csv_path = export_ggv_surface(env, csv_path)
%EXPORT_GGV_SURFACE Write the FULL true-simultaneous-load-transfer GGV
% envelope (sim/build_ggv_surface.m's output) to one tidy "long-format"
% CSV -- every (V, ay) grid node as its own row, so nothing about the
% envelope surface is summarized or thinned out.
%
%   csv_path = export_ggv_surface(env, csv_path)
%
%   env      : struct from build_ggv_surface.m (fields V, ay_frac,
%              ay_max_pure, ax_accel, ax_brake)
%   csv_path : output file path (default: 'results/ggv_surface.csv')
%
% Columns written (one row per (V, ay_frac) grid point, nV*n_ay rows):
%   V_mps        : speed [m/s]
%   ay_frac      : lateral demand as a fraction of this V's pure ay limit
%   ay_max_pure_mps2 : this V's pure (ax=0) lateral limit [m/s^2]
%   ay_mps2      : actual lateral acceleration this row represents
%                  (= ay_frac * ay_max_pure_mps2) [m/s^2]
%   ax_accel_mps2 : max forward acceleration at this (V, ay) [m/s^2], >=0
%   ax_brake_mps2 : max braking deceleration MAGNITUDE at this (V, ay)
%                   [m/s^2], >=0 (see build_ggv_surface.m header re: sign
%                   convention)
%
% This is the "entire envelope surface" export -- every grid node, not a
% down-sampled summary -- so it can be re-plotted, diffed against a future
% revision, or fed into a spreadsheet/other tool without MATLAB.
%
% See also: build_ggv_surface.m, plot_ggv_surface.m, demo_ggv_surface.m.

if nargin < 2 || isempty(csv_path)
    csv_path = fullfile('results', 'ggv_surface.csv');
end

out_dir = fileparts(csv_path);
if ~isempty(out_dir) && ~isfolder(out_dir)
    mkdir(out_dir);
end

nV = numel(env.V);
n_ay = numel(env.ay_frac);
n_rows = nV * n_ay;

% one row per (V, ay_frac) pair, V varying slowest (same order as before),
% built by vectorised indexing instead of a nested loop
[AYF, VV] = meshgrid(env.ay_frac(:)', env.V(:));       % nV x n_ay
AYM = repmat(env.ay_max_pure(:), 1, n_ay);
tr = @(M) reshape(M.', [], 1);                          % row-major flatten: V slowest
V_col           = tr(VV);
ay_frac_col     = tr(AYF);
ay_max_pure_col = tr(AYM);
ay_col          = tr(AYF .* AYM);
ax_accel_col    = tr(env.ax_accel);
ax_brake_col    = tr(env.ax_brake);

T = table(V_col, ay_frac_col, ay_max_pure_col, ay_col, ax_accel_col, ax_brake_col, ...
    'VariableNames', {'V_mps', 'ay_frac', 'ay_max_pure_mps2', 'ay_mps2', ...
                      'ax_accel_mps2', 'ax_brake_mps2'});

writetable(T, csv_path);
fprintf('export_ggv_surface: wrote %d rows (%d speeds x %d ay-fractions) to %s\n', ...
    n_rows, nV, n_ay, csv_path);

end
