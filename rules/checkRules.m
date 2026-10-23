function report = checkRules(car, opts)
%CHECKRULES The suite's ONE FSAE-rules checker: every rule either solver can
% evaluate numerically, in one table, each row citing its rule.
%
%   report = checkRules(car)
%   report = checkRules(car, opts)   opts.results = runAllEvents output (adds
%                                    the track average-speed rows), opts.veh
%                                    (reuse a built vehicle)
%
%   report.rows     struct array: name, rule, value, limit, pass, note, kind
%                   (kind = 'gate' counts toward allPass, 'info' is advisory)
%   report.table    the same as a table for display
%   report.allPass  true iff every 'gate' row passes
%   report.nFailed, report.failReasons
%
% Rules (Formula SAE Rules 2027 V1.0, 1 Sept 2026; D.* body text checked
% against the V0 draft in the Project, identical for these clauses):
%   V.1.2      wheelbase >= 1525 mm
%   V.1.3.2    smaller track >= 75 % of the larger
%   V.1.3.1 / IN.11.2.2  rollover: no roll at 60 deg tilt (~1.7 g) - rigid-body
%              CG-height ceiling h <= (narrower track/2)/tan(60 deg)
%   V.3.1.1    usable wheel travel >= 50 mm front and rear, damper compresses in bump
%   V.1.4.2    Lower Side Impact Structure <= 90 mm above ground (chassis input)
%   V.4.1      wheel (rim) diameter >= 203.2 mm
%   T.3.1.2.c  brakes capable of locking all four wheels (hardware lock margin >= 0)
%   IC.1.1.1.b displacement <= 710 cc
%   IC.2.4.3   restrictor <= 20.0 mm (gasoline) / 19.0 mm (E85)
%   D.11.1.1 / D.12.2.2  track average-speed envelopes (info, when results given)
%   D.11.1.1.d 9 m minimum outside-diameter hairpin -> steer angle the front
%              wheels must reach within the rack travel (info)
% This is NOT a full rules audit - it covers only what the models see.
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 2, opts = struct(); end
car = carDerive(car);
d = car.derived;
g = car.geometry;
rows = struct('name', {}, 'rule', {}, 'value', {}, 'limit', {}, 'pass', {}, 'note', {}, 'kind', {});
wb = g.wheelbase_m * 1000;
rows(end+1) = row('Wheelbase', 'V.1.2', wb, 1525, wb >= 1525, 'mm, must be >=', 'gate');
tr = 100 * min(g.trackFront_m, g.trackRear_m) / max(g.trackFront_m, g.trackRear_m);
rows(end+1) = row('Track ratio (smaller/larger)', 'V.1.3.2', tr, 75, tr >= 75, '%, must be >=', 'gate');
hMax = (min(g.trackFront_m, g.trackRear_m) / 2) / tand(60) * 1000;
hCG = car.mass.cgHeight_m * 1000;
rows(end+1) = row('CG height vs 60-deg tilt test (rigid-body pivot about the downhill contact line)', ...
    'V.1.3.1 / IN.11.2.2', hCG, hMax, hCG <= hMax, 'mm, must be <=', 'gate');
% kinematics-side rows (usable travel, damper direction, lower SIS) come
% from the same function the optimizer gates on
kin = d.rules.report;
for k = 1:numel(kin)
    if any(strcmp(kin(k).rule, {'V.1.2', 'V.1.3.2'})), continue, end   % already added above
    isInfo = strcmp(kin(k).rule, 'N/A (informational only)');
    if isInfo, kind = 'info'; rule = 'packaging'; else, kind = 'gate'; rule = kin(k).rule; end
    rows(end+1) = row(kin(k).name, rule, kin(k).value, kin(k).limit, kin(k).pass, kin(k).note, kind); %#ok<AGROW>
end
rimD = 2 * car.geometry.hpFront.wheel.rimRadius;
rows(end+1) = row('Wheel (rim) diameter', 'V.4.1', rimD, 203.2, rimD >= 203.2, 'mm, must be >=', 'gate');
ep = car.powertrain.engine;
rows(end+1) = row('Engine displacement', 'IC.1.1.1.b', ep.displacement_cc, 710, ep.displacement_cc <= 710, 'cc, must be <=', 'gate');
if strcmpi(ep.fuel, 'E85'), dMax = 19.0; rr = 'IC.2.4.3.b'; else, dMax = 20.0; rr = 'IC.2.4.3.a'; end
rows(end+1) = row(sprintf('Restrictor diameter (%s)', ep.fuel), rr, ep.restrictor_d_mm, dMax, ep.restrictor_d_mm <= dMax + 1e-9, 'mm, must be <=', 'gate');
% brake lock margin (T.3.1.2.c) at the V = 0 limit-braking state
if isfield(opts, 'veh') && ~isempty(opts.veh), veh = opts.veh; else, veh = build_vehicle(car); end
[~, b0, db] = solve_ax_limits(veh, 0, 0);
[FL, FR, RL, RR] = four_corner_loads(veh, -b0, 0, 0);
[~, xFL] = tire_peak_forces(FL, veh.tire); [~, xFR] = tire_peak_forces(FR, veh.tire);
[~, xRL] = tire_peak_forces(RL, veh.tire); [~, xRR] = tire_peak_forces(RR, veh.tire);
Fhw = db.brake_hw_axle_force_N;
mF = 100 * (Fhw(1) / (xFL + xFR) - 1);  mR = 100 * (Fhw(2) / (xRL + xRR) - 1);
rows(end+1) = row('Front brake hardware lock margin at max pedal force', 'T.3.1.2.c', mF, 0, mF >= 0, '%, must be >= (hardware force over tyre capacity)', 'gate');
rows(end+1) = row('Rear brake hardware lock margin at max pedal force',  'T.3.1.2.c', mR, 0, mR >= 0, '%, must be >=', 'gate');
% side-impact keep-out and tyre packaging (design screens, chassis placeholders)
rows(end+1) = row(sprintf('Side-impact keep-out clearance, worst fixed pickup (%s)', d.chassisSIS.worstPointName), ...
    'F.6.4.4 / F.7.5 (screen)', d.chassisSIS.worstClearanceMm, 0, ~d.chassisSIS.anyInsideZone, 'mm outside the zone, want >=', 'info');
if isfinite(d.packagingFront.minClearanceMm)
    rows(end+1) = row(sprintf('Front link-to-tyre clearance (%s)', d.packagingFront.minClearanceLink), 'packaging', ...
        d.packagingFront.minClearanceMm, 0, d.packagingFront.minClearanceMm > 0, 'mm centreline-to-tyre, want >', 'info');
    rows(end+1) = row(sprintf('Rear link-to-tyre clearance (%s)', d.packagingRear.minClearanceLink), 'packaging', ...
        d.packagingRear.minClearanceMm, 0, d.packagingRear.minClearanceMm > 0, 'mm centreline-to-tyre, want >', 'info');
end
% hairpin steer requirement (D.11.1.1.d: 9 m minimum OUTSIDE diameter)
[need, hs] = hairpinSteerNeed(g.wheelbase_m * 1000, g.trackFront_m * 1000, g.overallWidth_m * 1000);   % outer wheel on the 4.5 m circle + 1 deg slip margin
rows(end+1) = row('Outer-wheel steer at full lock vs the 9 m hairpin', 'D.11.1.1.d (design)', ...
    d.maxSteerOuter_deg, need, d.maxSteerOuter_deg >= need, sprintf('deg, want >= (%.1f no-slip + %.0f margin; inner wheel reaches %.1f)', hs.outerNoSlip_deg, hs.margin_deg, getfield_or(d, 'maxSteerInner_deg', NaN)), 'info');
% event average speeds (track-design envelopes) when results are supplied
if isfield(opts, 'results') && ~isempty(opts.results)
    R = opts.results;
    if isfield(R, 'autocross')
        v = R.autocross.res.length / R.autocross.res.lap_time * 3.6;
        rows(end+1) = row('Autocross average speed (illustrative layout)', 'D.11.1.1', v, 48, v >= 40 && v <= 48, 'km/h, design target 40-48', 'info');
    end
    if isfield(R, 'endurance')
        v = R.endurance.res.length / R.endurance.res.lap_time * 3.6;
        rows(end+1) = row('Endurance average speed (illustrative layout)', 'D.12.2.2', v, 57, v >= 48 && v <= 57, 'km/h, design target 48-57', 'info');
    end
end
report = struct();
report.rows = rows;
gate = rows(strcmp({rows.kind}, 'gate'));
report.allPass = all([gate.pass]);
report.nChecked = numel(gate);
report.nFailed = nnz(~[gate.pass]);
report.failReasons = arrayfun(@(r) sprintf('%s %s: %.2f (%s %.2f)', r.rule, r.name, r.value, r.note, r.limit), ...
    gate(~[gate.pass]), 'UniformOutput', false);
status = repmat("PASS", numel(rows), 1);
status(~[rows.pass]') = "FAIL";
status(~[rows.pass]' & strcmp({rows.kind}', 'info')) = "CHECK";
report.table = table(status, string({rows.rule}'), string({rows.name}'), [rows.value]', [rows.limit]', ...
    string({rows.note}'), string({rows.kind}'), ...
    'VariableNames', {'status', 'rule', 'check', 'value', 'limit', 'note', 'kind'});
end

function r = row(name, rule, value, limit, pass, note, kind)
r = struct('name', name, 'rule', rule, 'value', value, 'limit', limit, 'pass', logical(pass), 'note', note, 'kind', kind);
end
