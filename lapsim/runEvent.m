function out = runEvent(car, eventName, opts)
%RUNEVENT Headless pipeline: car -> vehicle -> GGV -> one dynamic event.
%
%   out = runEvent(car, 'Skidpad')
%   out = runEvent(car, 'Autocross', opts)
%
%   car        : car struct (car/carDefault.m); [] = the suite default
%   eventName  : 'Acceleration' | 'Skidpad' | 'Autocross' | 'Endurance'
%   opts (all optional):
%     .bench     struct for the D.9-D.13 points functions (e.g. .Tmin);
%                [] = raw times only
%     .track     a track struct to use instead of the rule/illustrative one
%                (e.g. a GPS import or a procedural layout)
%     .veh, .ggv reuse an already-built vehicle/envelope (fast repeated runs)
%     .V_grid, .n_loops, .mesh_m  solver numerics (default from car.sim)
%     .progress  function handle progress(fraction, message) for a UI
%     .model     'qss' (default from car.model) | 'transient' - the 7-DOF
%                time-domain solver (lapsim/transient/), with .dt,
%                .speedMargin, .maxSteer_deg, .useMex passed through
%
%   out.event, out.veh, out.ggv, out.track, out.res, out.pts,
%   out.n_laps / out.total_time_s / out.eff (Endurance only),
%   out.timing (seconds spent in each stage)
%
% This replaces gui/LTS_GUI_run.m (archived) as the one function the app,
% the examples and the tests all call, so they can never disagree.
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 3 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, msg) []);
bench = getfield_or(opts, 'bench', []);
V_grid  = getfield_or(opts, 'V_grid',  car.sim.V_grid_mps);
n_loops = getfield_or(opts, 'n_loops', car.sim.n_loops);
mesh_m  = getfield_or(opts, 'mesh_m',  car.sim.mesh_m);

t = struct();
prog(0.05, 'Building vehicle (kinematics + powertrain)');
t0 = tic;
if isfield(opts, 'veh') && ~isempty(opts.veh)
    veh = opts.veh;
else
    veh = build_vehicle(car);
end
t.vehicle_s = toc(t0);

prog(0.25, 'Building G-G-V envelope');
t0 = tic;
if isfield(opts, 'ggv') && ~isempty(opts.ggv)
    ggv = opts.ggv;
else
    ggv = build_ggv(veh, V_grid);
end
t.ggv_s = toc(t0);

prog(0.6, ['Simulating ' eventName]);
t0 = tic;
out = struct('event', eventName, 'veh', veh, 'ggv', ggv);
if isfield(opts, 'track') && ~isempty(opts.track)
    track = opts.track;
    tracks = [];
else
    tracks = tracks_fsae(mesh_m, veh);
    switch lower(eventName)
        case 'acceleration', track = tracks.accel;
        case 'skidpad',      track = tracks.skidpad;
        case 'autocross',    track = tracks.autocross_example;
        case 'endurance',    track = tracks.endurance_example;
        otherwise
            error('runEvent:badEvent', 'eventName must be Acceleration/Skidpad/Autocross/Endurance, got ''%s''.', eventName);
    end
end
out.track = track;
model = getfield_or(opts, 'model', getfield_or(car, 'model', 'qss'));
switch lower(model)
    case 'qss'
        out.res = lap_sim(track, veh, ggv, n_loops);
    case 'transient'
        % 7-DOF two-track time-domain lap on the QSS speed profile (Phase 2);
        % the QSS result rides along as out.res.qss for comparison
        to = struct('veh', veh, 'ggv', ggv, 'progress', @(f, m) prog(0.6 + 0.35 * f, ['Transient: ' m]));
        for f = {'dt', 'speedMargin', 'maxSteer_deg', 'useMex', 'gripCorrection'}
            if isfield(opts, f{1}), to.(f{1}) = opts.(f{1}); end
        end
        out.res = transientLapSim(track, car, to);
    otherwise
        error('runEvent:model', 'car.model must be ''qss'' or ''transient'' (got ''%s'').', model);
end
out.model = lower(model);
switch lower(eventName)
    case 'acceleration', out.pts = points_acceleration(out.res, bench);
    case 'skidpad',      out.pts = points_skidpad(out.res, bench);
    case 'autocross',    out.pts = points_autocross(out.res, bench);
    case 'endurance'
        if ~isempty(tracks), target = tracks.endurance_target_total_m; else, target = 22000; end
        out.n_laps = endurance_laps_for_distance(track.length, target);
        out.total_time_s = out.n_laps * out.res.lap_time;
        out.pts = points_endurance(out.res, out.n_laps, out.n_laps, bench);
        out.eff = efficiency_model(out.res, veh, out.n_laps, getfield_or(opts, 'benchEfficiency', []));
end
t.sim_s = toc(t0);
out.timing = t;
prog(1, 'Done');
end
