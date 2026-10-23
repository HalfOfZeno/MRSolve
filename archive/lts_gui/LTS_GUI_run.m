function out = LTS_GUI_run(top_overrides, nested_overrides, event_name, bench)
%LTS_GUI_RUN Headless simulation core behind gui/LTS_GUI.m -- deliberately
% separated from all UI code so it can be called and verified directly
% (no figure needed) and so the GUI itself stays a thin wrapper.
%
%   out = LTS_GUI_run(top_overrides, nested_overrides, event_name, bench)
%
%   top_overrides    : struct of TOP-LEVEL vehicle_params_default.m field
%                      overrides (mass_car, cg_height, LLTD_front,
%                      roll_center_height_front_m, brake_bias_front, ...)
%                      -- passed straight through to build_vehicle.m's
%                      name/value override mechanism. Pass struct() for
%                      all-default.
%   nested_overrides : struct of overrides for fields build_vehicle.m's
%                      simple top-level mechanism CANNOT reach (they live
%                      under veh.driveline/veh.engine, not veh.* itself):
%                        .diff_type               ('open'|'locked'|'lsd')
%                        .diff_torque_bias_ratio  (numeric)
%                        .launch_rpm              (numeric)
%                        .final_drive             (numeric -- the "main
%                                                   knob" driveline_params_
%                                                   default.m's own header
%                                                   says teams change when
%                                                   they change wheel size)
%                        .primary_reduction       (numeric)
%                        .gear_ratios             (numeric row vector,
%                                                   1st..Nth gear -- full
%                                                   replacement of the
%                                                   6-speed CBR600RR set)
%                        .driveline_efficiency    (numeric, 0-1)
%                      Any field left absent/empty keeps that default.
%                      Pass struct() for all-default.
%   event_name        : one of 'Acceleration','Skidpad','Autocross','Endurance'
%   bench              : OPTIONAL struct passed straight to the matching
%                        postprocess/points_*.m function (bench.Tmin, and
%                        bench.DOO/bench.OC where that event supports
%                        them). Omit or pass [] for raw-time-only output
%                        (no Score) -- see points_*.m headers for why a
%                        real Score needs competition-day data this tool
%                        cannot supply on its own.
%
%   out.veh, out.ggv, out.res, out.track, out.pts : the full pipeline output
%   out.event_name  : echoed back for display convenience
%   out.n_laps, out.total_time_s : Endurance only

if nargin < 3 || isempty(event_name)
    error('LTS_GUI_run:missingEvent', 'event_name is required.');
end
if nargin < 4
    bench = [];
end
if nargin < 2 || isempty(nested_overrides)
    nested_overrides = struct();
end
if nargin < 1 || isempty(top_overrides)
    top_overrides = struct();
end

%% Vehicle (top-level overrides via build_vehicle's own mechanism)
fn = fieldnames(top_overrides);
args = cell(1, 2*numel(fn));
for i = 1:numel(fn)
    args{2*i-1} = fn{i};
    args{2*i}   = top_overrides.(fn{i});
end
veh = build_vehicle(args{:});

% Nested overrides (driveline/engine) -- build_vehicle.m's override loop
% only reaches top-level p.* fields, so these are applied by hand here.
if isfield(nested_overrides, 'diff_type') && ~isempty(nested_overrides.diff_type)
    veh.driveline.diff_type = nested_overrides.diff_type;
end
if isfield(nested_overrides, 'diff_torque_bias_ratio') && ~isempty(nested_overrides.diff_torque_bias_ratio)
    veh.driveline.diff_torque_bias_ratio = nested_overrides.diff_torque_bias_ratio;
end
if isfield(nested_overrides, 'launch_rpm') && ~isempty(nested_overrides.launch_rpm)
    veh.engine.launch_rpm = nested_overrides.launch_rpm;
    if veh.engine.launch_rpm <= veh.engine.min_usable_rpm
        warning('LTS_GUI_run:launchRpm', ...
            'launch_rpm (%.0f) <= min_usable_rpm (%.0f): see build_vehicle.m''s own warning for why this breaks the launch-phase handoff.', ...
            veh.engine.launch_rpm, veh.engine.min_usable_rpm);
    end
end
if isfield(nested_overrides, 'final_drive') && ~isempty(nested_overrides.final_drive)
    veh.driveline.final_drive = nested_overrides.final_drive;
end
if isfield(nested_overrides, 'primary_reduction') && ~isempty(nested_overrides.primary_reduction)
    veh.driveline.primary_reduction = nested_overrides.primary_reduction;
end
if isfield(nested_overrides, 'gear_ratios') && ~isempty(nested_overrides.gear_ratios)
    veh.driveline.gear_ratios = nested_overrides.gear_ratios(:)'; % row vector
    veh.driveline.n_gears = numel(veh.driveline.gear_ratios); % kept consistent, see driveline_params_default.m
end
if isfield(nested_overrides, 'driveline_efficiency') && ~isempty(nested_overrides.driveline_efficiency)
    veh.driveline.driveline_efficiency = nested_overrides.driveline_efficiency;
end

%% GGV (once per vehicle)
V_grid = 0:0.25:45; % m/s, matches main_FSAE_LTS.m
ggv = build_ggv(veh, V_grid);

%% Track + event
tracks = tracks_fsae(1.0, veh);   % veh: skidpad path radius uses this car's width

out = struct();
out.veh = veh;
out.ggv = ggv;
out.event_name = event_name;

switch event_name
    case 'Acceleration'
        out.track = tracks.accel;
        out.res   = lap_sim(out.track, veh, ggv);
        out.pts   = points_acceleration(out.res, bench);
    case 'Skidpad'
        out.track = tracks.skidpad;
        out.res   = lap_sim(out.track, veh, ggv);
        out.pts   = points_skidpad(out.res, bench);
    case 'Autocross'
        out.track = tracks.autocross_example;
        out.res   = lap_sim(out.track, veh, ggv);
        out.pts   = points_autocross(out.res, bench);
    case 'Endurance'
        out.track = tracks.endurance_example;
        out.res   = lap_sim(out.track, veh, ggv);
        out.n_laps = endurance_laps_for_distance(out.track.length, tracks.endurance_target_total_m);
        out.total_time_s = out.n_laps * out.res.lap_time;
        out.pts   = points_endurance(out.res, out.n_laps, out.n_laps, bench);
    otherwise
        error('LTS_GUI_run:badEvent', ...
            'event_name must be one of Acceleration/Skidpad/Autocross/Endurance, got ''%s''.', event_name);
end

end
