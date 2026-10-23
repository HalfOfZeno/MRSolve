%DEMO_GGV_SURFACE Build the true simultaneous-load-transfer GGV envelope
% surface (sim/build_ggv_surface.m), compare it against the SUPERSEDED
% ellipse-formula GGV (sim/build_ggv.m + combined_ax_limit.m), export the
% entire surface to CSV, and plot both for visual comparison.
%
% UPDATE (2026-09-23): the surface built here is no longer just an
% additive diagnostic -- build_ggv.m now builds it by default and
% accel_ax_limit.m / backward_integration.m consume it directly (see
% ggv_surface_lookup.m), so the discrepancy quantified below is the gap
% that USED TO exist between what the solver reported and what this
% car's real 4-corner load-transfer physics actually allows. This demo
% still builds its own comparison `ggv` and `env` locally (rather than
% reading ggv.surface off a normal build_ggv() call) purely so the two
% methods can be shown side by side; main_FSAE_LTS.m and every other demo
% now get the corrected numbers automatically, with no extra step.

setup_paths();

veh = build_vehicle();
V_grid = 0:0.5:45;
n_ay = 21;

fprintf('Building ellipse-formula GGV (build_ggv.m)...\n');
% build_surface=false: this demo builds its own `env` explicitly right
% below for the side-by-side comparison, so building ggv.surface here too
% would just duplicate that same work.
ggv = build_ggv(veh, V_grid, false);

fprintf('Building true simultaneous-load-transfer GGV surface (build_ggv_surface.m)...\n');
env = build_ggv_surface(veh, V_grid, n_ay);

%% Quantify the discrepancy across the whole grid
nV = numel(env.V);
diff_accel = nan(nV, n_ay);
diff_brake = nan(nV, n_ay);

for iV = 1:nV
    V = env.V(iV);
    [ay_max_s, axa_s, axb_s] = ggv_lookup(V, ggv);
    for iAy = 1:n_ay
        ay_actual = env.ay_frac(iAy) * env.ay_max_pure(iV);
        ellipse_ax  = combined_ax_limit(axa_s, ay_actual, ay_max_s, ggv.tire_ellipse_exp);
        ellipse_axb = combined_ax_limit(abs(axb_s), ay_actual, ay_max_s, ggv.tire_ellipse_exp);
        diff_accel(iV, iAy) = env.ax_accel(iV, iAy) - ellipse_ax;
        diff_brake(iV, iAy) = env.ax_brake(iV, iAy) - ellipse_axb;
    end
end

pct_accel = 100 * diff_accel ./ max(abs(env.ax_accel), 1e-6);
pct_brake = 100 * diff_brake ./ max(abs(env.ax_brake), 1e-6);

% At ay_frac=1.0 the ellipse formula trivially forces ax=0 (no budget left
% at the pure lateral limit), so any nonzero surface value there reads as
% a ~100% "gap" -- a boundary artifact of the ratio, not a meaningful
% discrepancy. Report the interior grid (ay_frac < 1.0) as the headline
% number, and call out the boundary separately so a bare "100%" doesn't
% look like a bug.
interior = env.ay_frac < 0.999;
pct_accel_interior = pct_accel(:, interior);
pct_brake_interior = pct_brake(:, interior);

fprintf('\n=== Ellipse-formula vs. true-surface discrepancy (ay_frac < 1.0) ===\n');
fprintf('Acceleration: mean %.2f%%, max %.2f%% (surface minus ellipse, signed)\n', ...
    mean(pct_accel_interior(:), 'omitnan'), max(abs(pct_accel_interior(:))));
fprintf('Braking:      mean %.2f%%, max %.2f%% (surface minus ellipse, signed)\n', ...
    mean(pct_brake_interior(:), 'omitnan'), max(abs(pct_brake_interior(:))));
fprintf(['(At ay_frac=1.0 exactly, the ellipse formula always forces ax=0 by\n' ...
    'construction -- excluded above as a boundary artifact, not a real gap.)\n']);

[max_accel_pct, idx] = max(abs(pct_accel_interior(:)));
[iV_worst, iAy_worst] = ind2sub(size(pct_accel_interior), idx);
interior_idx = find(interior);
iAy_worst = interior_idx(iAy_worst);
fprintf(['\nLargest acceleration gap: %.1f%% at V=%.1f m/s, ay_frac=%.2f.\n' ...
    'At V<=~%.0f m/s this car is engine-torque-limited in a straight line\n' ...
    '(engine force < rear-tire traction capacity) -- the ellipse formula\n' ...
    'shrinks that ENGINE ceiling under lateral load via sqrt(1-r^2) as if it\n' ...
    'were a tire-grip ceiling, which is not physically correct: engine torque\n' ...
    'does not care about lateral tire load. The true surface instead holds\n' ...
    'ax_accel flat at the engine limit until tire grip actually becomes\n' ...
    'binding, so it is LESS conservative (predicts more available corner-exit\n' ...
    'acceleration) exactly where this car is power-limited rather than\n' ...
    'grip-limited. Braking''s smaller gap has no engine involved (all 4\n' ...
    'wheels brake) -- that residual is the genuine diagonal-load-transfer\n' ...
    'effect (e.g. trail-braking loading the front-outside tire) this surface\n' ...
    'was built to capture.\n'], ...
    max_accel_pct, env.V(iV_worst), env.ay_frac(iAy_worst), env.V(iV_worst));

%% Export the full envelope surface
csv_path = export_ggv_surface(env, fullfile('results', 'ggv_surface.csv'));

%% Plot both surfaces overlaid
plot_ggv_surface(env, ggv, 'Endurance-class vehicle');

fprintf('\nDone. Full surface exported to %s.\n', csv_path);
fprintf('As of 2026-09-23, main_FSAE_LTS.m and every other demo already use this\n');
fprintf('surface (via build_ggv.m''s default build_surface=true + ggv_surface_lookup.m)\n');
fprintf('for their actual reported lap times -- the discrepancy quantified above is\n');
fprintf('the gap that USED TO exist before that wiring, not a live gap in this run.\n');
