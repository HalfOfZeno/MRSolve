function S = drivelineSpec(car, opts)
%DRIVELINESPEC The driveline as a spec sheet (14 Oct 2026): gearbox and
% primary ratios (REAL), the chain final drive as sprocket teeth with the
% chain length and centre distance (powertrain/driveline/chainDrive.m),
% the overall ratio and the speed at redline in every gear, the gear used
% and engine speed at each event's average speed, the differential, and
% the half-shaft angle check from the derived kinematics.
%
%   S = drivelineSpec(car)
%   S = drivelineSpec(car, opts)   opts.results (runAllEvents output) for
%                                  the per-event gear use
%   S.gears: table gear | ratio | overall | V at redline [km/h] | V at min
%            usable rpm; S.chain; S.diff; S.lines (plain language)
if nargin < 2, opts = struct(); end
car = carDerive(car);
dl = car.powertrain.driveline; ep = car.powertrain.engine; r = car.geometry.wheelRadius_m;
n = dl.n_gears;
teethF = getfield_or(dl, 'frontSprocketTeeth', round(13)); teethR = getfield_or(dl, 'rearSprocketTeeth', round(13 * dl.final_drive));
chain = chainDrive(teethF, teethR, getfield_or(dl, 'chainPitch_mm', 15.875), getfield_or(dl, 'chainCentreTarget_mm', 400));
rows = cell(n, 5);
for g = 1:n
    overall = gear_total_ratio(g, dl);
    rows(g, :) = {g, dl.gear_ratios(g), overall, 3.6 * ep.redline_rpm * 2 * pi / 60 * r / overall, 3.6 * ep.min_usable_rpm * 2 * pi / 60 * r / overall};
end
S.gears = cell2table(rows, 'VariableNames', {'Gear', 'Ratio', 'Overall', 'V_redline_kmh', 'V_minRpm_kmh'});
S.chain = chain; S.chain.frontTeeth = teethF; S.chain.rearTeeth = teethR; S.chain.pitch_mm = getfield_or(dl, 'chainPitch_mm', 15.875);
S.finalDriveFromTeeth = teethR / teethF; S.finalDriveUsed = dl.final_drive;
S.diff = struct('type', dl.diff_type, 'torqueBiasRatio', dl.diff_torque_bias_ratio, 'inboard', car.powertrain.rearDriveInboard);
d = car.derived;
S.halfShaft = struct('angleAtRide_deg', getfield_or(d, 'halfShaftAngleRide_deg', NaN), 'maxOverTravel_deg', getfield_or(d, 'halfShaftAngleMax_deg', NaN), 'cvLimit_deg', car.chassis.cvMaxAngle_deg);
% gear use at the events' average speeds
S.events = table();
res = getfield_or(opts, 'results', []);
if ~isempty(res) && isfield(res, 'autocross')
    names = {'accel', 'skidpad', 'autocross', 'endurance'}; rowsE = cell(0, 4);
    for k = 1:4
        if ~isfield(res, names{k}), continue, end
        o = res.(names{k});
        Vavg = o.track.length / o.res.lap_time;
        [~, rpmU, gearU] = wheel_force_at_speed(Vavg, ep, dl, r);
        rowsE(end+1, :) = {names{k}, Vavg * 3.6, gearU, rpmU}; %#ok<AGROW>
    end
    S.events = cell2table(rowsE, 'VariableNames', {'Event', 'Vavg_kmh', 'Gear', 'rpm'});
end
S.lines = {
    sprintf('Final drive %d / %d = %.3f (model uses %.3f): %s chain, %d links, centre distance %.1f mm (target %.0f), %.0f deg wrap on the front sprocket.', ...
        teethR, teethF, S.finalDriveFromTeeth, dl.final_drive, chainName(S.chain.pitch_mm), chain.links, chain.centre_mm, getfield_or(dl, 'chainCentreTarget_mm', 400), chain.wrapFront_deg)
    sprintf('Gears 1-%d overall %.1f .. %.1f; %.0f km/h at redline in top gear.', n, gear_total_ratio(1, dl), gear_total_ratio(n, dl), S.gears.V_redline_kmh(n))
    sprintf('Differential: %s, torque bias ratio %.1f, %s.', dl.diff_type, dl.diff_torque_bias_ratio, ternary(S.diff.inboard, 'chassis-mounted (inboard) with half shafts', 'outboard'))
    };
if abs(S.finalDriveFromTeeth - dl.final_drive) > 1e-6
    S.lines{end+1} = sprintf('NOTE: the sprocket teeth (%.3f) and dl.final_drive (%.3f) disagree - optimizeDriveline writes both.', S.finalDriveFromTeeth, dl.final_drive);
end
end

function s = chainName(p)
switch round(p * 100)
    case 1588, s = '520 / 525 / 530 (5/8 in pitch)';
    case 1270, s = '420 / 428 (1/2 in pitch)';
    otherwise, s = sprintf('%.3f mm pitch', p);
end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
