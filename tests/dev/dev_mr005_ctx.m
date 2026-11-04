% dev_mr005_ctx (4 Nov 2026): the shared frame-sizing context of MR005 stage 3, computed WHILE the corner solves run: the
% kerb-strike factors (36-state transient), the lap-spectrum fatigue history (6 endurance courses) and the exchange
% rates (points per kg / per N m/deg, finite differences on the direct scorer), all on the MR005 seed car = MR005 stations
% + MR004's clearance-checked corners (the rear moved with the wheelbase). The corner pick changes the wheel rates and the
% pickups by little; MR004's stage 3 likewise took them from its first combination. Writes reports/MR005/stage3ctx.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o4 = fullfile(root, 'reports', 'MR004');
fprintf('MR005 frame context start %s\n', datestr(now));
car = carMR005(struct('geometry', false, 'frame', false)); Ly = load(fullfile(out, 'MR005_layout.mat'));
F4 = load(fullfile(o4, 'solve_front_car_trayC.mat')); R4 = load(fullfile(o4, 'solve_rear_carC.mat'));
dL = 1000 * car.geometry.wheelbase_m - 1550; hr = R4.hp;
pts = {'wheel', 'center0'; 'upper', 'ballJoint0'; 'lower', 'ballJoint0'; 'tie', 'outer0'; 'pushrod', 'inboardOnArm'; 'upper', 'axisPoint'; 'lower', 'axisPoint'; ...
       'tie', 'inner0'; 'bellcrank', 'pivot'; 'bellcrank', 'pushrodArmPoint0'; 'bellcrank', 'damperArmPoint0'; 'damper', 'chassisPoint'; 'driveshaft', 'inboardPoint'};
for k = 1:size(pts, 1), if isfield(hr, pts{k, 1}) && isfield(hr.(pts{k, 1}), pts{k, 2}), hr.(pts{k, 1}).(pts{k, 2}) = hr.(pts{k, 1}).(pts{k, 2}) + [dL 0 0]; end, end
for w = {'upper', 'lower'}, if isfield(hr.(w{1}), 'legPoints'), hr.(w{1}).legPoints = hr.(w{1}).legPoints + [dL 0 0]; end, end
car.geometry.hpFront = F4.hp; car.geometry.hpRear = hr; car.geometry.wheelbaseBallJoint_mm = hr.lower.ballJoint0(1) - F4.hp.lower.ballJoint0(1);
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
vf = fullfile(out, 'ctx_variables.txt'); exportFrameVariables(car, Ly.S, Ly.B, vf);
[R, cF, P, info] = mr005Frame(car, vf, struct('score', @mr005Score));
ctxF = rmfield(info, 'FM');
fprintf('context: %.3f pt/kg, %.4f pt per 100 N m/deg (base %.2f pts); seed-geometry frame %.2f kg -> %.2f pts\n', ctxF.ppk, 100 * ctxF.ppK, ctxF.p0, R.mass_kg, P);
save(fullfile(out, 'stage3ctx.mat'), 'ctxF', 'R', 'P');
fprintf('CTX DONE %s\n', datestr(now));
