function [results, t_base] = sensitivity_sweep(track, params, opts)
%SENSITIVITY_SWEEP One-parameter-at-a-time (OFAT) lap-time sensitivity
%analysis -- the numeric engine behind a "tornado chart."
%
%   [results, t_base] = sensitivity_sweep(track, params, opts)
%
% WHAT THIS ANSWERS: of all the parameters a team could spend engineering
% time/money/weight tuning (mass, CG height, roll-stiffness split, tire
% compound, aero package, differential, brake bias, ...), which ones
% actually move the lap time the most? This is the single most useful
% question a design director can ask before committing limited team
% resources to a subsystem -- and it is answered here by literally
% re-running the full lap simulation with each parameter nudged up and
% down from baseline, one at a time, and recording the lap-time change.
%
% METHOD (one-factor-at-a-time / OFAT sensitivity):
%   1. Build the baseline vehicle (build_vehicle with no overrides) and
%      simulate it once to get t_base = baseline lap time.
%   2. For each parameter in `params`, build TWO perturbed vehicles: one
%      with that single parameter nudged DOWN, one nudged UP, with every
%      other parameter held at its baseline value. Simulate both.
%   3. Record dt_low = t_low - t_base and dt_high = t_high - t_base, and
%      rank every parameter by impact = max(|dt_low|, |dt_high|).
% This is deliberately the SIMPLEST possible sensitivity method: it does
% not capture interaction effects between parameters (e.g. maybe a
% stiffer front ARB only helps if paired with more front downforce --
% OFAT can't see that, only a full factorial or Monte-Carlo sweep can).
% It is, however, exactly the right first tool: cheap (linear in the
% number of parameters, not exponential), easy to interpret (one number
% per parameter), and it is what a "tornado chart" -- a completely
% standard decision-support tool in engineering and finance -- IS, by
% definition. Reach for a full factorial sweep only after OFAT has told
% you which 2-3 parameters are worth that much more expensive analysis.
%
% WHY REBUILD THE GGV EVERY TIME (not just re-run lap_sim): almost every
% parameter here (mass, CG height, tire mu, aero coefficients, LLTD,
% differential) changes the vehicle's fundamental GGV envelope (the max
% achievable ax/ay at each speed), not just how the point-mass solver
% uses it -- so the GGV has to be rebuilt from the perturbed vehicle
% before the lap can be re-simulated, exactly as build_vehicle+build_ggv
% are meant to be chained (see sim/lap_sim.m).
%
% INPUTS
%   track  : a track struct from tracks_fsae() or generate_procedural_track()
%            (closed or open, same as any other lap_sim input). Use a
%            representative event track -- Autocross or Endurance, not
%            Acceleration or Skidpad, since those two events have so
%            little "line" to them that several parameters (LLTD_front,
%            differential, racing-line-adjacent effects) will show near-
%            zero sensitivity purely because the event itself doesn't
%            exercise them, not because the parameter doesn't matter on
%            course.
%   params : struct array, one entry per parameter to sweep, with fields:
%              .name        - display name for plots/tables, e.g.
%                              'Mass (kg)'
%              .field       - dot-path string into the veh struct
%                              returned by build_vehicle(), e.g.
%                              'mass_car', 'cg_height', 'tire.muy0',
%                              'aero.CL', 'driveline.diff_torque_bias_ratio'
%                              -- NOT 'mass_total' (see note below; sweep
%                              'mass_car' instead, the field the team
%                              actually controls)
%              .delta_frac  - OPTIONAL: fractional perturbation, e.g.
%                              0.10 sweeps baseline*0.90 to baseline*1.10
%              .delta_abs   - OPTIONAL: absolute perturbation, e.g. 0.05
%                              sweeps baseline-0.05 to baseline+0.05.
%                              Use this for parameters where a % change
%                              is meaningless or misleading, e.g.
%                              LLTD_front and weight_dist_front (already
%                              fractions near 0.5, where "+-10%" of a
%                              small-magnitude quantity near zero would
%                              be a trivially small sweep) or
%                              brake_bias_front.
%            Exactly one of delta_frac / delta_abs must be given per
%            parameter (an error is raised otherwise).
%   opts   : OPTIONAL struct:
%              .n_loops  - laps passed to lap_sim for the closed-track
%                          speed-solve iteration (default 3, matching
%                          the rest of this codebase's demos)
%              .V_grid   - speed grid passed to build_ggv (default
%                          0:0.25:45, matching build_vehicle/main_FSAE_LTS)
%              .verbose  - print progress as each parameter is swept
%                          (default true)
%
% OUTPUT
%   results : struct array, same length and order as `params`, SORTED by
%             descending impact (results(1) is the most lap-time-
%             sensitive parameter), each entry with fields:
%               .name, .field                  (copied from params)
%               .baseline_value                (value in build_vehicle())
%               .low_value,  .high_value        (the two perturbed values)
%               .t_low, .t_high                 (lap times at each)
%               .dt_low, .dt_high                (t_low/high - t_base, signed)
%               .impact                          (max(|dt_low|,|dt_high|))
%   t_base  : baseline lap time [s], for convenience (also embedded in
%             every results(i).dt_* as the reference point).
%
% USE plot_tornado.m to visualize `results` as an actual tornado chart.
%
% EXAMPLE
%   track = generate_procedural_track('autocross', struct('seed', 101));
%   params(1) = struct('name','Car mass (kg)',        'field','mass_car',       'delta_frac',0.10, 'delta_abs',[]);
%   params(2) = struct('name','CG height (m)',        'field','cg_height',       'delta_frac',0.15, 'delta_abs',[]);
%   params(3) = struct('name','LLTD front',           'field','LLTD_front',      'delta_frac',[],   'delta_abs',0.10);
%   [results, t_base] = sensitivity_sweep(track, params);
%   plot_tornado(results, t_base);
%
% See also: demo_sensitivity.m for a ready-made 11-parameter sweep,
% plot_tornado.m, build_vehicle.m, build_ggv.m, lap_sim.m.

if nargin < 3 || isempty(opts)
    opts = struct();
end
if ~isfield(opts, 'n_loops') || isempty(opts.n_loops)
    opts.n_loops = 3;
end
if ~isfield(opts, 'V_grid') || isempty(opts.V_grid)
    opts.V_grid = 0:0.25:45;
end
if ~isfield(opts, 'verbose') || isempty(opts.verbose)
    opts.verbose = true;
end

n = numel(params);

% --- Baseline ---
% Full envelope (with the (V, ay) surface) for every run, so the baseline
% here matches main_FSAE_LTS.m exactly. Until 2026-09-24 this used
% build_surface=false to save time; the shared vectorized kernel
% (sim/solve_ax_limits.m) made the surface about as cheap as the 1-D
% envelope, so the approximation is no longer needed.
veh_base = build_vehicle();
ggv_base = build_ggv(veh_base, opts.V_grid);
res_base = lap_sim(track, veh_base, ggv_base, opts.n_loops);
t_base = res_base.lap_time;

if opts.verbose
    fprintf('Baseline lap time: %.4f s\n', t_base);
    fprintf('%-28s %10s %10s %10s %10s\n', 'Parameter', 'Low', 'High', 'dt_low', 'dt_high');
end

results = repmat(struct('name', '', 'field', '', 'baseline_value', 0, ...
    'low_value', 0, 'high_value', 0, 't_low', 0, 't_high', 0, ...
    'dt_low', 0, 'dt_high', 0, 'impact', 0), n, 1);

for i = 1:n
    p = params(i);

    has_frac = isfield(p, 'delta_frac') && ~isempty(p.delta_frac);
    has_abs  = isfield(p, 'delta_abs')  && ~isempty(p.delta_abs);
    if has_frac == has_abs
        error('sensitivity_sweep:badDelta', ...
            'Parameter ''%s'': specify exactly one of delta_frac or delta_abs.', p.name);
    end

    baseline_value = get_nested_field(veh_base, p.field);

    if has_frac
        low_value  = baseline_value * (1 - p.delta_frac);
        high_value = baseline_value * (1 + p.delta_frac);
    else
        low_value  = baseline_value - p.delta_abs;
        high_value = baseline_value + p.delta_abs;
    end

    is_nested = any(p.field == '.');
    if is_nested
        % Nested fields (tire.*, aero.*, engine.*, driveline.*) have no
        % OTHER quantity in build_vehicle.m derived from them -- except
        % the automatic engine.launch_rpm (peak restricted torque), which
        % an engine.* perturbation leaves at its baseline value; sweep
        % engine breathing parameters with that in mind -- so mutating
        % a copy of the already-built baseline vehicle is safe and exact
        % -- and it is also the ONLY option, since build_vehicle.m's own
        % varargin overrides only reach its top-level fields (nested
        % structs are always rebuilt fresh from their _default()
        % functions regardless of what is passed in).
        veh_low  = set_nested_field(veh_base, p.field, low_value);
        veh_high = set_nested_field(veh_base, p.field, high_value);
    else
        % Top-level fields are a different story: some of them feed a
        % DERIVED quantity that build_vehicle.m computes ONCE at build
        % time -- mass_total = mass_car + mass_driver (line ~20), and
        % Fz_front_static/Fz_rear_static = f(weight_dist_front,
        % mass_total) (line ~29). Mutating veh_base.weight_dist_front (or
        % .mass_car/.mass_driver) AFTER the vehicle is already built
        % leaves those derived fields silently stale at their OLD value,
        % so the perturbation would look like it changed the parameter
        % but the physics wouldn't actually feel it. (Caught by exactly
        % this symptom: an early version of this function swept
        % weight_dist_front by direct mutation and got impact = 0.0000
        % -- a hard zero across BOTH directions on a parameter that
        % obviously should matter, which is the tell that a perturbation
        % silently didn't take effect, as opposed to a genuinely small
        % (not necessarily zero) impact from a parameter the physics DOES
        % consume, like brake_bias_front -- wired into the braking limit
        % (sim/solve_ax_limits.m), so it legitimately shows nonzero
        % impact whenever the fixed bias isn't already the speed's ideal
        % split; see demo_sensitivity.m's ranked output.)
        % The fix: re-run build_vehicle() itself with the override, which
        % re-derives mass_total and the static axle loads correctly, the
        % same way any other build_vehicle('field', value) call would.
        if strcmp(p.field, 'mass_total')
            error('sensitivity_sweep:massTotalNotOverridable', ...
                'mass_total is DERIVED inside build_vehicle.m (mass_car + mass_driver) and gets recomputed immediately after any override, so it cannot be swept directly -- sweep ''mass_car'' (or ''mass_driver'') instead.');
        end
        veh_low  = build_vehicle(p.field, low_value);
        veh_high = build_vehicle(p.field, high_value);
    end

    ggv_low  = build_ggv(veh_low, opts.V_grid);
    res_low  = lap_sim(track, veh_low, ggv_low, opts.n_loops);
    t_low    = res_low.lap_time;

    ggv_high = build_ggv(veh_high, opts.V_grid);
    res_high = lap_sim(track, veh_high, ggv_high, opts.n_loops);
    t_high   = res_high.lap_time;

    dt_low  = t_low  - t_base;
    dt_high = t_high - t_base;

    results(i).name           = p.name;
    results(i).field          = p.field;
    results(i).baseline_value = baseline_value;
    results(i).low_value      = low_value;
    results(i).high_value     = high_value;
    results(i).t_low          = t_low;
    results(i).t_high         = t_high;
    results(i).dt_low         = dt_low;
    results(i).dt_high        = dt_high;
    results(i).impact         = max(abs(dt_low), abs(dt_high));

    if opts.verbose
        fprintf('%-28s %10.4f %10.4f %10.4f %10.4f\n', p.name, low_value, high_value, dt_low, dt_high);
    end
end

[~, order] = sort([results.impact], 'descend');
results = results(order);

end

% ======================================================================
% Local helpers: generic get/set of a possibly-nested struct field given
% a dot-path string (e.g. 'tire.muy0'). These are intentionally generic
% (recurse to arbitrary depth) rather than hardcoded to the one level of
% nesting the current veh struct happens to have, so this file keeps
% working unchanged if vehicle_params_default.m grows deeper nesting.
% ======================================================================

function val = get_nested_field(s, path)
parts = strsplit(path, '.');
val = s;
for i = 1:numel(parts)
    val = val.(parts{i});
end
end

function s = set_nested_field(s, path, val)
parts = strsplit(path, '.');
s = set_nested_field_recurse(s, parts, val);
end

function s = set_nested_field_recurse(s, parts, val)
if isscalar(parts)
    s.(parts{1}) = val;
else
    s.(parts{1}) = set_nested_field_recurse(s.(parts{1}), parts(2:end), val);
end
end
