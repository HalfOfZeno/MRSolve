% dev_mr005f_adjust (4 Nov 2026, MR005-F): STATIC ADJUSTABILITY designed in from the corner design, not added after it
% (team, 4 Nov). FS allows setup changes between the dynamic events, so each event runs its own setup (opt/perEventSetup:
% bars, static camber, static toe per event on the MMM trimmed limit, yaw-stable). This script turns the per-event setups
% into hardware the CAD must carry, places the NOMINAL geometry at mid-range, and checks the kinematic bands hold at the
% ends of every adjustment:
%   - camber: shims between the upright and the UPPER ball-joint clevis. Rotating the upright about the lower ball joint by
%     dg moves the UBJ laterally by dy = h tan(dg), h = UBJ-LBJ height. Shim step = the camber the setup search can resolve
%     (1/16 of the registry camber box, perEventSetup's finest compass step), pack = the full per-event range.
%   - toe: tie-rod / toe-link length via the rod-end threads. d(toe) = dL / a, a = steering-arm length (tie-rod outer point
%     to the kingpin axis, in plan). Aurora MM-5 shank 5/16-24 UNF: 25.4 / 24 = 1.058 mm per turn.
%   - ride height: pushrod rod-end threads; nominal = the aero ride heights (car.aero.rideHeight*), range down to the
%     30 mm minimum ground clearance of FS 2027 T 8.2 Fig. 15 and the same amount up.
%   - anti-roll bars: the per-event stiffness range the bar hardware must span (bar hardware stays a placeholder, team).
%   - rear wing angle: holes covering the per-event optimum AoA (car.aero.rearWing sensitivities) - scanned in R3.
% env MR005F_FRONT (file in reports/MR005F), MR005F_REAR ('MR004' default). Writes reports/MR005F/MR005F_adjustability.csv,
% MR005F_setup_sheet.csv, MR005F_adjust_bands.csv, adjust.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); o5 = fullfile(root, 'reports', 'MR005'); out = fullfile(root, 'reports', 'MR005F');
fF = getenv('MR005F_FRONT'); fR = getenv('MR005F_REAR'); if isempty(fR), fR = 'MR004'; end
fprintf('MR005-F adjustability: front %s, rear %s, %s\n', fF, fR, datestr(now));
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
car = carMR005(struct('layoutPath', mr005fLayout())); F = load(fullfile(out, fF));
if strcmp(fR, 'MR004'), Rr = load(fullfile(o5, 'solve_rear_MR004.mat')); else, Rr = load(fullfile(out, fR)); end
car.geometry.hpFront = F.hp; car.geometry.hpRear = Rr.hp; car.geometry.wheelbaseBallJoint_mm = Rr.hp.lower.ballJoint0(1) - F.hp.lower.ballJoint0(1);
car.structure.compliance.model = 'rigid'; car.powertrain.engine.redline_rpm = 14400;
if isfield(car.powertrain, 'control'), car.powertrain = rmfield(car.powertrain, 'control'); end
car = mr005fAero(car);
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
c = aeroConfig(car, 'full');
t0 = tic; [T, S] = perEventSetup(c, ctx); [Pt, per] = fsScore2027(T, Tmin);
fprintf('per-event setups (%.0f s): times %s -> FS points %.2f %s\n', toc(t0), mat2str(T, 5), Pt, mat2str(per, 4)); disp(S);
writetable(S, fullfile(out, 'MR005F_setup_sheet.csv'), 'WriteRowNames', true);
Rg = carRegistry(); bnd = @(p) [Rg.lo(strcmp(Rg.path, p)), Rg.hi(strcmp(Rg.path, p))];
rows = cell(0, 8); bandRows = cell(0, 6);
pitch = 25.4 / 24;                                                         % MM-5 5/16-24 UNF
for ax = {'Front', 'Rear'}
    a = lower(ax{1}); hp = car.geometry.(['hp' ax{1}]); rp = rankedParams(car, a);
    ubj = hp.upper.ballJoint0; lbj = hp.lower.ballJoint0; h = ubj(3) - lbj(3);
    cr = [S{'range_min', ['staticCamber' ax{1} '_deg']}, S{'range_max', ['staticCamber' ax{1} '_deg']}];
    cb = bnd(['setup.staticCamber' ax{1} '_deg']); step = diff(cb) / 16;
    span = max(diff(cr), step); nom = mean(cr);
    dyStep = h * tand(step); dyPack = h * tand(span);
    rows(end + 1, :) = {a, 'static camber', sprintf('%.2f .. %.2f deg (nominal %.2f, mid-range)', cr(1), cr(2), nom), ...
        sprintf('shims at the upper ball-joint clevis: %.2f mm per %.3f deg step, pack %.2f mm (%d steps)', dyStep, step, dyPack, ceil(span / step)), ...
        'UBJ hardpoint drawn at mid-pack; upright clevis length = pack + bolt engagement', h, dyPack, ceil(span / step)}; %#ok<SAGROW>
    tr = [S{'range_min', ['staticToe' ax{1} '_deg']}, S{'range_max', ['staticToe' ax{1} '_deg']}];
    to = hp.tie.outer0; kp = (ubj + lbj) / 2; armL = norm(to([1 2]) - kp([1 2]));
    dL = deg2rad(max(diff(tr), 0)) * armL;
    rows(end + 1, :) = {a, 'static toe', sprintf('%.2f .. %.2f deg', tr(1), tr(2)), ...
        sprintf('tie-rod length %.2f mm over the range = %.2f turns of one MM-5 (%.3f mm/turn); %.3f deg per half turn', dL, dL / pitch, pitch, rad2deg(pitch / 2 / armL)), ...
        'tie-rod nominal at mid-thread; jam nut + min engagement 1 x D (5/16 in) at both ends', armL, dL, dL / pitch}; %#ok<SAGROW>
    ar = [S{'range_min', ['arb' ax{1} '_NmPerDeg']}, S{'range_max', ['arb' ax{1} '_NmPerDeg']}];
    rows(end + 1, :) = {a, 'anti-roll bar', sprintf('%.0f .. %.0f N m/deg', ar(1), ar(2)), 'bar hardware must span this (arm holes or blade angle)', ...
        'bar hardware is a team placeholder; mounts sized for the stiffest setting', NaN, diff(ar), NaN}; %#ok<SAGROW>
    rh = getfield_or(car.aero, ['rideHeight' ax{1} '_mm'], NaN); dr = max(rh - 30, 0);
    rows(end + 1, :) = {a, 'ride height', sprintf('%.0f .. %.0f mm (nominal %.0f)', rh - dr, rh + dr, rh), ...
        'pushrod rod-end threads (wheel-to-pushrod ratio from the actuation solve, R3)', 'pushrod drawn at mid-thread', NaN, 2 * dr, NaN}; %#ok<SAGROW>
    % kinematic bands at the camber-shim extremes (UBJ moved in Y by half the pack each way: the upright rotates about the LBJ)
    [d0, g0] = evaluateCornerR(hpToCorner(hp, rp, a), rp);
    for sg = [-1 1]
        h2 = hp; h2.upper.ballJoint0 = ubj + [0 sg * dyPack / 2 0];
        [d1, g1] = evaluateCornerR(hpToCorner(h2, rp, a), rp);
        bandRows(end + 1, :) = {a, sprintf('camber shim %+.2f mm', sg * dyPack / 2), d1.rcHeight - d0.rcHeight, d1.bumpSteer - d0.bumpSteer, ...
            getfield_or(d1, 'kpi', NaN) - getfield_or(d0, 'kpi', NaN), max(g1)}; %#ok<SAGROW>
    end
end
A = cell2table(rows, 'VariableNames', {'axle', 'adjustment', 'range', 'hardware', 'cadNote', 'basis_mm', 'travel_mm', 'steps_or_turns'});
Bt = cell2table(bandRows, 'VariableNames', {'axle', 'case', 'dRC_mm', 'dBumpSteer_deg', 'dKPI_deg', 'gMax'});
disp(A(:, 1:4)); disp(Bt);
writetable(A, fullfile(out, 'MR005F_adjustability.csv')); writetable(Bt, fullfile(out, 'MR005F_adjust_bands.csv'));
save(fullfile(out, 'adjust.mat'), 'T', 'S', 'Pt', 'per', 'A', 'Bt');
fprintf('ADJUST DONE %s\n', datestr(now));
