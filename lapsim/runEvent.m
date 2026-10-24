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
%     .racingLine  true | false | struct - OPTIMAL DRIVING (24 Oct 2026):
%                drive the optimal line inside the lane instead of the
%                centreline (default car.sim.racingLine.enabled, false). A
%                struct overrides car.sim.racingLine's fields (method
%                'curvature' | 'time', maxIter, margin_m, smoothing, cache)
%                and switches it on. Autocross / Endurance only - Skidpad
%                and Acceleration have fixed rule geometry (out.racingLineNote).
%                The line is computed by lapsim/computeRacingLine.m for
%                THIS car's GGV and cached in-session, then lap_sim (or the
%                transient driver) runs on the new path.
%
%   out.event, out.veh, out.ggv, out.track, out.res, out.pts,
%   out.n_laps / out.total_time_s / out.eff (Endurance only),
%   out.timing (seconds spent in each stage),
%   with the racing line: out.trackCentreline (the lane centreline the
%   line was built from) and out.res.racingLine = struct(x, y, s, kappa,
%   offset_m, lapTimeCentreline_s, lapTime_s, gain_s, ...) - the time a
%   perfect driver finds purely from LINE CHOICE on this track.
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
% ---- optimal driving: the racing line inside the lane (24 Oct 2026) ----
rlCar = getfield_or(getfield_or(car, 'sim', struct()), 'racingLine', struct());
rlOpt = getfield_or(opts, 'racingLine', []);
useRL = logical(getfield_or(rlCar, 'enabled', false));
if isstruct(rlOpt)
    useRL = true;
    fnR = fieldnames(rlOpt);
    for k = 1:numel(fnR), rlCar.(fnR{k}) = rlOpt.(fnR{k}); end
elseif ~isempty(rlOpt)
    useRL = logical(rlOpt);
end
rlInfo = [];
if useRL
    if any(strcmpi(eventName, {'Acceleration', 'Skidpad'}))
        out.racingLineNote = sprintf(['%s: no line optimisation - the rule geometry is fixed (a 75 m straight / ' ...
            'a circle driven hugging the inner cones), so the centreline IS the line.'], eventName);
    else
        out.trackCentreline = track;
        [track, rlInfo] = computeRacingLine(track, veh, ggv, rlCar, ...
            struct('n_loops', n_loops, 'progress', @(f, m) prog(0.5 + 0.1 * f, m)));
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
if ~isempty(rlInfo)
    out.res.racingLine = struct('x', track.x, 'y', track.y, 's', track.s, 'kappa', track.kappa, ...
        'offset_m', rlInfo.offset_m, 'lapTimeCentreline_s', rlInfo.lapTimeCentreline_s, ...
        'lapTime_s', rlInfo.lapTime_s, 'gain_s', rlInfo.gain_s, 'method', rlInfo.method, ...
        'margin_m', rlInfo.margin_m, 'width_m', rlInfo.width_m, 'fellBackToCentreline', rlInfo.fellBackToCentreline, ...
        'history', rlInfo.history, 'note', rlInfo.note, 'key', rlInfo.key);
    % lapTime_s / gain_s are QSS-vs-QSS (line choice alone); res.lap_time is
    % whatever model ran (the transient driver on the line, when selected)
end
switch lower(eventName)
    case 'acceleration', out.pts = points_acceleration(out.res, bench);
    case 'skidpad',      out.pts = points_skidpad(out.res, bench);
    case 'autocross',    out.pts = points_autocross(out.res, bench);
    case 'endurance'
        if ~isempty(tracks), target = tracks.endurance_target_total_m; else, target = 22000; end
        lapLength = track.length;
        if isfield(out, 'trackCentreline'), lapLength = out.trackCentreline.length; end   % the organisers count laps on the course, not the line
        out.n_laps = endurance_laps_for_distance(lapLength, target);
        out.total_time_s = out.n_laps * out.res.lap_time;
        out.pts = points_endurance(out.res, out.n_laps, out.n_laps, bench);
        out.eff = efficiency_model(out.res, veh, out.n_laps, getfield_or(opts, 'benchEfficiency', []));
end
t.sim_s = toc(t0);
out.timing = t;
prog(1, 'Done');
end
