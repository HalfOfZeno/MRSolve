% dev_mr005_frontB (4 Nov 2026): MR005-B front (user, 4 Nov: "MR005B"). MR004's front WISHBONES (its clearance-checked
% trayC solve) on the MR005 stations - on the 7-DOF transient MR004 scored 217.9 vs MR005's front 201.2 like for like (the
% MR005 front: RC 169 mm, Ackermann -14 %, trail 57 mm; MR004's: 119 mm, +100 %, 47 mm). Wishbone inboard pickups and
% both ball joints HELD; the tie rod (steering arm + rack end) and the actuation re-solved: the 1595 mm wheelbase's hairpin
% lock (MR004's steering is 0.62 deg short), bump steer, Ackermann, the rim envelope, 40 deg transmission angle, 15 mm
% frame-tube clearance. env MR005_B_SHIFT = ball-joint shift rearward, mm (0, or 27: trail 47.5 -> ~20 at unchanged caster).
% Scored on the QSS (FS 2027, with MR005's sized frame) and the 7-DOF (accel / skid / autocross). Writes solve_front_B<shift>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o3 = fullfile(root, 'reports', 'MR003'); o4 = fullfile(root, 'reports', 'MR004');
dx = str2double(getenv('MR005_B_SHIFT')); if isnan(dx), dx = 0; end
fprintf('MR005-B front (ball joints %+d mm) start %s\n', dx, datestr(now));
car = carMR005(struct('frame', false)); Ly = load(fullfile(out, 'MR005_layout.mat')); F4 = load(fullfile(o4, 'solve_front_car_trayC.mat'));
hp = F4.hp; hp.upper.ballJoint0 = hp.upper.ballJoint0 + [dx 0 0]; hp.lower.ballJoint0 = hp.lower.ballJoint0 + [dx 0 0]; hp.tie.outer0 = hp.tie.outer0 + [dx 0 0];
car.geometry.hpFront = hp; car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - hp.lower.ballJoint0(1);
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
vf = fullfile(tempdir, sprintf('mr005_B%d_vars.txt', dx)); exportFrameVariables(car, Ly.S, Ly.B, vf); FM = frameMacroModel(vf);
X = FM.X; E = FM.E; mem = FM.members; em = FM.elMember; V = FM.V; nm = mem.name(em); role = mem.role(em);
skip = strcmp(role, 'engine') | contains(nm, {'rocker lateral', 'damper lateral', 'rear damper bridge'});
A = X(E(:, 1), :); B = X(E(:, 2), :); k = ~skip & min(A(:, 1), B(:, 1)) < V.FH_X + 150 & max(A(:, 2), B(:, 2)) > -30;
ak = car.chassis.actuationKeepOutFront; ak.frameTubes = [A(k, :), B(k, :), repmat(31.75 / 2, nnz(k), 1)];
ak.pushrodR = car.structure.compliance.linkTube_mm(1) / 2; ak.damperBodyR = car.setup.damper.envelope.bodyR_mm; ak.hostClearance = 5;
car.chassis.actuationKeepOutFront = ak;
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
fx = {'upper.bj', 'upper.mf', 'upper.mr', 'lower.bj', 'lower.mf', 'lower.mr'};
[hpB, RR] = optimizeCornerRanked(car, 'front', struct('seed', 'car', 'nStarts', 6, 'stages', 'both', 'rng', 11, 'fixed', {fx}, 'progress', prog));
rp = rankedParams(car, 'front'); c1 = hpToCorner(hpB, rp, 'front'); [d1, g1] = evaluateCornerR(c1, rp); [da1, ga1] = evaluateActuationR(c1, rp);
fprintf('MR005-B%d: feasible %d gMax %.3g | bump %.3f rollC %.3f RC %.1f caster %.2f kpi %.2f scrub %.1f trail %.1f anti %.1f ackermann %.1f outer lock %.2f toeLink %.2f\n', ...
    dx, RR.feasible, max([g1(:); ga1(:)]), d1.bumpSteer, d1.rollCamber, d1.rcHeight, d1.caster, d1.kpi, d1.scrub, d1.trail, d1.anti, d1.ackermann, d1.outerLock, d1.toeLinkRatio);
fprintf('  actuation MR %.3f prog %.3f, transmission angle %.1f, tube clearance g %.1f\n', da1.motionRatio, da1.progression, getfield_or(da1, 'transmissionAngleMin_deg', NaN), getfield_or(da1, 'tubeClearanceG', NaN));
hp = hpB; RRB = RR; save(fullfile(out, sprintf('solve_front_B%d.mat', dx)), 'hp', 'RR', 'd1', 'g1', 'da1', 'dx');
% QSS on MR005's sized frame (only the front corner differs from MR005 A: 336.12)
c5 = carMR005(); c5 = mr005SetGeo(c5, hpB, c5.geometry.hpRear);
[P, T, Ab, per] = mr005Score(c5);
fprintf('MR005-B%d QSS: %.2f %s times %s bars %s (A: 336.12)\n', dx, P, mat2str(per, 4), mat2str(T, 5), mat2str(round(Ab)));
% 7-DOF, same frame (A with frame: 216.99, times [3.966 5.056 72.060 75.958])
L = load(fullfile(o3, 'stage1i_surface.mat'), 'ctx', 'Vc'); J = load(fullfile(o3, 'stage1j.mat'), 'Tmin');
c = c5; c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400; if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
cf = bestArbMMM(aeroConfig(c, 'full')); Tt = T; ev = {'Acceleration', 'Skidpad', 'Autocross'};
for q = 1:3
    try, o = runEvent(cf, ev{q}, struct('model', 'transient', 'progress', @(f, m) [])); Tt(q) = o.res.lap_time; catch err, fprintf('%s transient failed: %s\n', ev{q}, err.message); end
end
Tt(4) = T(4) * Tt(3) / T(3); [Pt, pert] = fsScore2027(Tt, J.Tmin);
fprintf('MR005-B%d 7-DOF: %.2f %s (times %s) (A: 216.99)\n', dx, mean(Pt), mat2str(pert, 4), mat2str(Tt, 5));
save(fullfile(out, sprintf('solve_front_B%d.mat', dx)), 'P', 'T', 'per', 'Pt', 'Tt', 'pert', '-append');
fprintf('FRONTB DONE %s\n', datestr(now));
