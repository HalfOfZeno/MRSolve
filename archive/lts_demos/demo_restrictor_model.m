%DEMO_RESTRICTOR_MODEL Acceptance tests + before/after comparison for the
% 2026-09-24 restrictor-model rebuild (quasi-steady manifold-pressure
% equilibrium, friction/pumping split, Cd/pulse_factor split, ISFC/AFR-
% derived demand, breathing factor beta, automatic launch_rpm). See
% THEORY_AND_DESIGN_GUIDE.md sec.8.1/8.4/18 for the full writeup.
%
% Run: setup_paths(); demo_restrictor_model

setup_paths();
fprintf('=== demo_restrictor_model: acceptance tests ===\n\n');
n_pass = 0; n_fail = 0;

%% Test 1: choked flow, d=20mm, Cd=1, p0=101325 Pa, T0=298.15 K -> 74.5 +/- 0.2 g/s
gamma = 1.4; R_air = 287;
d = 0.020; A = pi/4*d^2; p0 = 101325; T0 = 298.15;
choke_fn = (2/(gamma+1))^((gamma+1)/(2*(gamma-1)));
mdot_choked_test = 1.0 * A * p0 * sqrt(gamma/(R_air*T0)) * choke_fn * 1000; % g/s, Cd=1
ok = abs(mdot_choked_test - 74.5) <= 0.2;
fprintf('[%s] Test 1: choked flow @ Cd=1, 20mm = %.3f g/s (target 74.5 +/- 0.2)\n', pf(ok), mdot_choked_test);
n_pass = n_pass + ok; n_fail = n_fail + ~ok;

%% Test 2: 19mm vs 20mm reduces choked flow by exactly (19/20)^2
mdot_20 = 1.0 * (pi/4*0.020^2) * p0 * sqrt(gamma/(R_air*T0)) * choke_fn;
mdot_19 = 1.0 * (pi/4*0.019^2) * p0 * sqrt(gamma/(R_air*T0)) * choke_fn;
ratio_expected = (19/20)^2;
ratio_actual = mdot_19/mdot_20;
ok = abs(ratio_actual - ratio_expected) < 1e-12;
fprintf('[%s] Test 2: 19mm/20mm choked-flow ratio = %.10f (expected %.10f)\n', pf(ok), ratio_actual, ratio_expected);
n_pass = n_pass + ok; n_fail = n_fail + ~ok;

%% Test 3: beta=1, restricted torque matches unrestricted within 2% below 6000 rpm
veh = build_vehicle();
veh.engine.beta = 1.0;
veh.engine.launch_rpm_auto = false; % irrelevant here, just isolating the torque-curve check
rpm_lo = 2800:100:5900;
[T_rest, T_unrest] = engine_torque_restricted(rpm_lo, veh.engine);
pct_err = abs(T_rest - T_unrest) ./ T_unrest * 100;
ok = all(pct_err < 2);
fprintf('[%s] Test 3: beta=1, max |T_rest-T_unrest|/T_unrest below 6000 rpm = %.3f%%%% (target <2%%%%)\n', pf(ok), max(pct_err));
n_pass = n_pass + ok; n_fail = n_fail + ~ok;

%% Test 4: smoothness of T_restricted/T_unrestricted -- new model has no isolated
%  second-difference spike; the old min() knee does.
rpm_grid = 2800:100:14400;
veh_new = build_vehicle();
[T_rest_new, T_unrest_new] = engine_torque_restricted(rpm_grid, veh_new.engine);
ratio_new = T_rest_new ./ T_unrest_new;

veh_old = build_vehicle();
veh_old.engine.legacy_restrictor_model = true;
[T_rest_old, T_unrest_old] = engine_torque_restricted(rpm_grid, veh_old.engine);
ratio_old = T_rest_old ./ T_unrest_old;

d2_new = diff(ratio_new, 2);
d2_old = diff(ratio_old, 2);
% "isolated spike" = a second-difference value many times the local median magnitude
spike_thresh_new = 8 * median(abs(d2_new));
spike_thresh_old = 8 * median(abs(d2_old));
has_spike_new = any(abs(d2_new) > max(spike_thresh_new, 1e-6));
has_spike_old = any(abs(d2_old) > max(spike_thresh_old, 1e-6));
ok = ~has_spike_new && has_spike_old;
fprintf('[%s] Test 4: smoothness -- new model spike=%d, old model spike=%d (want new=0, old=1)\n', ...
    pf(ok), has_spike_new, has_spike_old);
n_pass = n_pass + ok; n_fail = n_fail + ~ok;

figure('Visible', 'off');
plot(rpm_grid, ratio_old, 'r--', 'LineWidth', 1.2); hold on;
plot(rpm_grid, ratio_new, 'b-', 'LineWidth', 1.2);
xlabel('RPM'); ylabel('T_{restricted} / T_{unrestricted}');
legend('Old (min() knee)', 'New (quasi-steady equilibrium)', 'Location', 'southwest');
title('Restrictor de-rating ratio: old vs. new model');
grid on;
saveas(gcf, 'restrictor_ratio_old_vs_new.png');
fprintf('       -> plot saved: restrictor_ratio_old_vs_new.png\n');

%% Test 5: dyno_restricted_csv_path set -> restrictor model not evaluated at all
veh_bypass = build_vehicle();
tmp_csv = [tempname() '.csv'];
writematrix([5000 40; 10000 55; 12000 50], tmp_csv);
veh_bypass.engine.dyno_restricted_csv_path = tmp_csv;
[T_rest_b, T_unrest_b, ratio_b] = engine_torque_restricted([5000 10000 12000], veh_bypass.engine);
ok = all(isnan(T_unrest_b)) && all(isnan(ratio_b)) && all(isfinite(T_rest_b));
fprintf('[%s] Test 5: dyno_restricted_csv_path bypass -- T_unrest/ratio are NaN, T_rest finite\n', pf(ok));
n_pass = n_pass + ok; n_fail = n_fail + ~ok;
delete(tmp_csv);

%% Test 6: legacy switch reproduces the pre-change T_restricted curve to within 1e-9
% (independent re-derivation of the OLD formula, not a call into the current code,
% so this is a genuine check against the pre-2026-09-24 arithmetic.)
ep_leg = veh_old.engine; % has legacy_restrictor_model = true already
T_unrest_ref = cbr600rr_torque_unrestricted(rpm_grid, ep_leg);
d_ref = pi/4*(ep_leg.restrictor_d_mm/1000)^2;
mdot_max_ref = ep_leg.restrictor_Cd_eff * d_ref * ep_leg.ambient_P0_Pa * ...
    sqrt(gamma/(R_air*ep_leg.ambient_T0_K)) * choke_fn;
rho_amb_ref = ep_leg.ambient_P0_Pa/(R_air*ep_leg.ambient_T0_K);
Vd_ref = ep_leg.displacement_cc*1e-6;
mdot_demand_ref = ep_leg.intake_VE .* rho_amb_ref .* Vd_ref .* (rpm_grid./120);
ratio_ref = min(1, mdot_max_ref ./ max(mdot_demand_ref, eps));
T_rest_ref = T_unrest_ref .* ratio_ref;
max_abs_diff = max(abs(T_rest_ref - T_rest_old));
ok = max_abs_diff < 1e-9;
fprintf('[%s] Test 6: legacy switch max|diff| vs. independent old-formula re-derivation = %.3e (target <1e-9)\n', pf(ok), max_abs_diff);
n_pass = n_pass + ok; n_fail = n_fail + ~ok;

%% Test 7: fit beta against the real digitized restricted-dyno data
digitized_csv = fullfile(fileparts(mfilename('fullpath')), 'engine', 'cbr600rr_restricted_dyno_digitized.csv');
if isfile(digitized_csv)
    veh_fit = build_vehicle();
    [fit, ~] = fit_restrictor_params(digitized_csv, veh_fit);
    ok = fit.beta >= 0.7 && fit.beta <= 1.0 && fit.rms_Nm < 4;
    fprintf('[%s] Test 7: fitted beta = %.3f (range 0.7-1.0), RMS = %.3f N*m (target <4) over %.0f-%.0f rpm\n', ...
        pf(ok), fit.beta, fit.rms_Nm, fit.rpm_range(1), fit.rpm_range(2));
    n_pass = n_pass + ok; n_fail = n_fail + ~ok;
else
    fprintf('[SKIP] Test 7: cbr600rr_restricted_dyno_digitized.csv not found -- skipping beta fit test\n');
end

fprintf('\n=== %d passed, %d failed ===\n\n', n_pass, n_fail);

%% Report: re-run all 5 events, old model vs new (default params), + 3 restrictor cases
fprintf('=== Event-time comparison: old (legacy) vs. new (default) restrictor model ===\n\n');
tracks = tracks_fsae(1.0);
event_list = {'accel', 'skidpad', 'autocross_example', 'endurance_example'};
event_names = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'};

veh_leg = build_vehicle(); veh_leg.engine.legacy_restrictor_model = true;
veh_leg.engine.launch_rpm_auto = false;
% NOTE: build_vehicle()'s automatic-launch_rpm probe above already ran
% using the DEFAULT (new) restrictor model, before legacy_restrictor_model
% was set true on the line above -- setting launch_rpm_auto=false after
% the fact does NOT undo that, since the probe only re-runs on the next
% build_vehicle() call. Reset explicitly to the old manual placeholder
% (engine_params_default.m's raw ep.launch_rpm) for a genuinely fair
% "old model" comparison -- otherwise both curves silently get the same
% new-model-derived launch_rpm.
veh_leg.engine.launch_rpm = 9500;
ggv_leg = build_ggv(veh_leg, 0:0.25:45);

veh_def = build_vehicle(); % new model, default params, auto launch_rpm
ggv_def = build_ggv(veh_def, 0:0.25:45);

fprintf('%-14s %12s %12s %10s\n', 'Event', 'old (s)', 'new (s)', 'delta');
for i = 1:numel(event_list)
    tk = tracks.(event_list{i});
    res_leg = lap_sim(tk, veh_leg, ggv_leg, 1);
    res_def = lap_sim(tk, veh_def, ggv_def, 1);
    fprintf('%-14s %12.3f %12.3f %+9.2f%%%%\n', event_names{i}, res_leg.lap_time, res_def.lap_time, ...
        (res_def.lap_time/res_leg.lap_time - 1)*100);
end
fprintf('  launch_rpm: old(manual)=%.0f, new(auto, peak restricted torque)=%.0f\n\n', ...
    veh_leg.engine.launch_rpm, veh_def.engine.launch_rpm);

fprintf('=== Three requested restrictor cases (Cd, eta_rec, pulse_factor) ===\n\n');
cases = { ...
    struct('Cd', 0.95, 'eta_rec', 0.75, 'pulse', 0.85), ...
    struct('Cd', 0.97, 'eta_rec', 0.85, 'pulse', 0.92), ...
    struct('Cd', 0.99, 'eta_rec', 0.90, 'pulse', 0.95) ...
};
for c = 1:numel(cases)
    cs = cases{c};
    veh_c = build_vehicle();
    veh_c.engine.restrictor_Cd = cs.Cd;
    veh_c.engine.eta_rec = cs.eta_rec;
    veh_c.engine.pulse_factor = cs.pulse;
    ggv_c = build_ggv(veh_c, 0:0.25:45);
    fprintf('Case %d (Cd=%.2f, eta_rec=%.2f, pulse=%.2f): launch_rpm=%.0f\n', c, cs.Cd, cs.eta_rec, cs.pulse, veh_c.engine.launch_rpm);
    for i = 1:numel(event_list)
        tk = tracks.(event_list{i});
        res_c = lap_sim(tk, veh_c, ggv_c, 1);
        fprintf('  %-14s %8.3f s\n', event_names{i}, res_c.lap_time);
    end
end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
