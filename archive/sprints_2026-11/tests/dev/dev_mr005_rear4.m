% dev_mr005_rear4 (4 Nov 2026): the third rear candidate for MR005 - MR004's clearance-checked rear (solve_rear_carC), moved
% with the wheelbase (+45.3 mm), feasible on the MR005 frame as it stands (corner and actuation g 0). Same car otherwise
% (MR005 A front, A's sized frame): QSS + 7-DOF. A = 336.12 / 216.99.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o3 = fullfile(root, 'reports', 'MR003'); o4 = fullfile(root, 'reports', 'MR004');
fprintf('MR005 rear = MR004 start %s\n', datestr(now));
c5 = carMR005(); R4 = load(fullfile(o4, 'solve_rear_carC.mat')); dL = 1000 * c5.geometry.wheelbase_m - 1550; hr = R4.hp;
pts = {'wheel', 'center0'; 'upper', 'ballJoint0'; 'lower', 'ballJoint0'; 'tie', 'outer0'; 'pushrod', 'inboardOnArm'; 'upper', 'axisPoint'; 'lower', 'axisPoint'; ...
       'tie', 'inner0'; 'bellcrank', 'pivot'; 'bellcrank', 'pushrodArmPoint0'; 'bellcrank', 'damperArmPoint0'; 'damper', 'chassisPoint'; 'driveshaft', 'inboardPoint'};
for k = 1:size(pts, 1), if isfield(hr, pts{k, 1}) && isfield(hr.(pts{k, 1}), pts{k, 2}), hr.(pts{k, 1}).(pts{k, 2}) = hr.(pts{k, 1}).(pts{k, 2}) + [dL 0 0]; end, end
for w = {'upper', 'lower'}, if isfield(hr.(w{1}), 'legPoints'), hr.(w{1}).legPoints = hr.(w{1}).legPoints + [dL 0 0]; end, end
c5 = mr005SetGeo(c5, c5.geometry.hpFront, hr); hp = hr;
[P, T, Ab, per] = mr005Score(c5); fprintf('rear MR004 QSS: %.2f %s times %s bars %s (A: 336.12)\n', P, mat2str(per, 4), mat2str(T, 5), mat2str(round(Ab)));
L = load(fullfile(o3, 'stage1i_surface.mat'), 'ctx', 'Vc'); J = load(fullfile(o3, 'stage1j.mat'), 'Tmin');
c = c5; c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400; if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
cf = bestArbMMM(aeroConfig(c, 'full')); Tt = T; ev = {'Acceleration', 'Skidpad', 'Autocross'};
for q = 1:3
    try, o = runEvent(cf, ev{q}, struct('model', 'transient', 'progress', @(f, m) [])); Tt(q) = o.res.lap_time; catch err, fprintf('%s transient failed: %s\n', ev{q}, err.message); end
end
Tt(4) = T(4) * Tt(3) / T(3); [Pt, pert] = fsScore2027(Tt, J.Tmin);
fprintf('rear MR004 7-DOF: %.2f %s (times %s) (A: 216.99)\n', mean(Pt), mat2str(pert, 4), mat2str(Tt, 5));
save(fullfile(out, 'solve_rear_MR004.mat'), 'hp', 'P', 'T', 'per', 'Pt', 'Tt', 'pert');
fprintf('REAR4 DONE %s\n', datestr(now));
