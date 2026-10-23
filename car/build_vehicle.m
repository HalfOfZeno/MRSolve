function veh = build_vehicle(varargin)
%BUILD_VEHICLE Assemble the full vehicle model struct used by the lap-sim
% pipeline (GGV construction, lap simulation, efficiency model).
%
%   veh = build_vehicle()                      % the suite's default car (carDefault.m)
%   veh = build_vehicle(car)                   % a given car struct (the suite's single
%                                              %   source of truth - see car/carDefault.m)
%   veh = build_vehicle(car, 'mass_car', 210)  % ...with top-level overrides on top
%   veh = build_vehicle('mass_car', 210, ...)  % overrides on the default car
%
% The returned struct groups: mass/geometry (veh.*), tire params
% (veh.tire), aero params (veh.aero), engine params (veh.engine), and
% driveline params (veh.driveline) so every other function in the repo
% only needs to be passed `veh`. veh.car keeps the car struct it was
% built from (with its solved kinematics in veh.car.derived).
%
% SUITE NOTE (28 Sep 2026): suspension-derived fields (LLTD_front, roll
% centre heights, roll gradient, roll-camber coefficients) are solved from
% the car's hardpoints by car/carDerive.m. Overriding one of them here is
% allowed (sweeps do it) but it then no longer matches the hardpoints.

if ~isempty(varargin) && isstruct(varargin{1}) && isfield(varargin{1}, 'geometry')
    car = varargin{1};
    varargin(1) = [];
else
    car = carDefault();
end
car = carDerive(car);
p = carVehicleParams(car);


% allow simple name/value overrides of the top-level params. Validated
% (2026-09-24, review R2-L8): a DERIVED field is an error (it would be
% silently recomputed), an unknown name is a warning (usually a typo, e.g.
% 'LLTD_Front', which would otherwise be ignored without a trace).
if mod(numel(varargin), 2) ~= 0
    error('build_vehicle:nameValue', 'Overrides must be name/value pairs.');
end
derived = {'mass_total', 'Fz_front_static', 'Fz_rear_static'};
optional = {'brake_MC_bore_rear_in'};          % read by consumers when present
for i = 1:2:numel(varargin)
    name = varargin{i};
    if any(strcmp(name, derived))
        error('build_vehicle:derivedField', '''%s'' is derived inside build_vehicle -- override its inputs instead (e.g. mass_car).', name);
    end
    if ~isfield(p, name) && ~any(strcmp(name, optional))
        warning('build_vehicle:unknownField', 'Unknown vehicle parameter ''%s'' (typo?) -- it is stored but nothing reads it.', name);
    end
    p.(name) = varargin{i+1};
end
p.mass_total = p.mass_car + p.mass_driver;
% a hand-overridden roll-centre height / roll-camber coefficient / roll
% gradient means the caller wants the scalar model, not the kinematic curves
kinScalars = {'roll_center_height_front_m', 'roll_center_height_rear_m', 'roll_camber_coeff_front', ...
              'roll_camber_coeff_rear', 'roll_gradient_deg_per_g', 'static_camber_front_deg', 'static_camber_rear_deg'};
if isfield(p, 'kin') && any(ismember(varargin(1:2:end), kinScalars))
    p.kin.useRollCurves = false;
end
% keep derived geometry consistent with overridden tracks (2026-09-24)
overridden = varargin(1:2:end);
if any(strcmp(overridden, 'tire_section_width_m')) && ~any(strcmp(overridden, 'overall_width_allowance_m'))
    p.overall_width_allowance_m = p.tire_section_width_m + 0.02;
end
if ~any(strcmp(overridden, 'overall_width_m'))
    p.overall_width_m = max(p.track_front, p.track_rear) + p.overall_width_allowance_m;
end

veh = p;
veh.tire      = car.tires;
veh.aero      = car.aero;
veh.engine    = car.powertrain.engine;
veh.driveline = car.powertrain.driveline;
veh.car       = car;

% --- Automatic launch_rpm (added 2026-09-24, restrictor-model rebuild) ---
% Set launch_rpm to the RPM of PEAK RESTRICTED torque, computed with the
% restrictor model this vehicle actually uses (legacy or new -- whichever
% engine_torque_restricted.m would pick), so it stays correct if a caller
% has already overridden any restrictor/breathing parameter above.
% Clamped to stay strictly above min_usable_rpm (the launch/normal-gear-
% search handoff continuity invariant checked below) even if the raw
% peak happens to sit at/under it. Manual override: set
% veh.engine.launch_rpm_auto = false to keep whatever launch_rpm value is
% already in veh.engine (e.g. from a name/value override above).
if isfield(veh.engine, 'launch_rpm_auto') && veh.engine.launch_rpm_auto
    rpm_probe = (veh.engine.min_usable_rpm + 1) : 50 : veh.engine.redline_rpm;
    T_probe = engine_torque_restricted(rpm_probe, veh.engine);
    [~, i_pk] = max(T_probe);
    veh.engine.launch_rpm = max(rpm_probe(i_pk), veh.engine.min_usable_rpm + 1);
end

% Static (V=0) axle loads, no aero
veh.Fz_front_static = p.weight_dist_front * p.mass_total * 9.81;
veh.Fz_rear_static  = (1 - p.weight_dist_front) * p.mass_total * 9.81;

% --- Rule-compliance sanity checks (warnings only, never hard errors) ---
% V.1.2 is reported once per MATLAB session: sweeps call build_vehicle
% hundreds of times and the default hardpoint-derived wheelbase (1.520 m)
% is 5 mm short -- a design finding the team has to act on, not something
% to repeat on every call. (warning('on','build_vehicle:wheelbase') plus
% "clear build_vehicle" re-arms it.)
persistent wheelbaseWarned
if p.wheelbase < 1.525 && isempty(wheelbaseWarned)
    warning('build_vehicle:wheelbase', ...
        ['Wheelbase %.3f m is below the FSAE minimum of 1.525 m (rule V.1.2). The default comes from ', ...
         'the suspension hardpoints'' wheel centres -- move the rear pickups back (or the front ', ...
         'forward) by at least %.0f mm. Shown once per session.'], p.wheelbase, 1000*(1.525 - p.wheelbase));
    wheelbaseWarned = true;
end
track_ratio = min(p.track_front, p.track_rear) / max(p.track_front, p.track_rear);
if track_ratio < 0.75
    warning('build_vehicle:track', ...
        'Smaller track is only %.0f%% of the larger; rule V.1.3.2 requires >= 75%%.', track_ratio*100);
end
if strcmpi(veh.engine.fuel, 'E85') && veh.engine.restrictor_d_mm > 19.0 + 1e-9
    warning('build_vehicle:restrictorE85', ...
        'E85 requires a restrictor of 19.0 mm or less (rule IC.2.4.3.b); veh.engine.restrictor_d_mm = %.1f mm.', veh.engine.restrictor_d_mm);
elseif veh.engine.restrictor_d_mm > 20.0 + 1e-9
    warning('build_vehicle:restrictor', ...
        'Gasoline requires a restrictor of 20.0 mm or less (rule IC.2.4.3.a); veh.engine.restrictor_d_mm = %.1f mm.', veh.engine.restrictor_d_mm);
end
if veh.engine.displacement_cc > 710
    warning('build_vehicle:displacement', ...
        'Displacement %.0f cc exceeds the 710 cc limit (rule IC.1.1.1.b).', veh.engine.displacement_cc);
end
if isfield(veh.engine, 'launch_rpm') && ~isempty(veh.engine.launch_rpm) ...
        && veh.engine.launch_rpm <= veh.engine.min_usable_rpm
    warning('build_vehicle:launchRpm', ...
        ['ep.launch_rpm (%.0f) is <= ep.min_usable_rpm (%.0f): the launch-phase/', ...
         'normal-gear-search handoff in wheel_force_at_speed.m will not be continuous. ', ...
         'Set launch_rpm above min_usable_rpm (see engine_params_default.m).'], ...
        veh.engine.launch_rpm, veh.engine.min_usable_rpm);
end

end
