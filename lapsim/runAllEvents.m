function all = runAllEvents(car, bench, opts)
%RUNALLEVENTS Car -> vehicle -> GGV -> all four dynamic events -> D.9-D.13 points.
%
%   all = runAllEvents(car)               raw times (no competition benchmarks)
%   all = runAllEvents(car, bench)        bench.accel.Tmin, bench.skidpad.Tmin,
%                                         bench.autocross.Tmin, bench.endurance.Tmin
%                                         (TOTAL run time), bench.efficiency (see
%                                         scoring/efficiency_model.m)
%   all = runAllEvents(car, bench, opts)  opts.progress(fraction, msg), opts.V_grid, ...
%
%   all.veh, all.ggv, all.accel/.skidpad/.autocross/.endurance (runEvent
%   outputs), all.scores (per event), all.total (fsae_total_score), all.summary
%   (one-row table for reports / sweeps).
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 2, bench = struct(); end
if nargin < 3 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, msg) []);
events = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'};
keys   = {'accel', 'skidpad', 'autocross', 'endurance'};

prog(0.02, 'Building vehicle');
veh = build_vehicle(car);
prog(0.15, 'Building G-G-V envelope');
ggv = build_ggv(veh, getfield_or(opts, 'V_grid', car.sim.V_grid_mps));
all = struct('veh', veh, 'ggv', ggv);
eo = opts; eo.veh = veh; eo.ggv = ggv; eo.progress = @(f, m) [];
for k = 1:4
    prog(0.2 + 0.18*(k-1), ['Simulating ' events{k}]);
    eo.bench = getfield_or(bench, keys{k}, []);
    if strcmp(keys{k}, 'endurance'), eo.benchEfficiency = getfield_or(bench, 'efficiency', []); end
    all.(keys{k}) = runEvent(car, events{k}, eo);
end
prog(0.95, 'Scoring');
scores = struct('accel', all.accel.pts.Score, 'skidpad', all.skidpad.pts.Score, ...
    'autocross', all.autocross.pts.Score, 'endurance', all.endurance.pts.Score, ...
    'efficiency', all.endurance.eff.Score);
all.scores = scores;
all.total = fsae_total_score(scores);
all.summary = table(all.accel.res.lap_time, all.skidpad.res.lap_time, all.autocross.res.lap_time, ...
    all.endurance.res.lap_time, all.endurance.n_laps, all.endurance.total_time_s, ...
    all.endurance.eff.fuel_L_per_lap, all.endurance.eff.CO2_kg_per_lap, all.total.sum, ...
    'VariableNames', {'accel_s', 'skidpad_s', 'autocross_s', 'endurance_lap_s', 'endurance_laps', ...
    'endurance_total_s', 'fuel_L_per_lap', 'CO2_kg_per_lap', 'points_available'});
prog(1, 'Done');
end
