% dev_mr005_realism (4 Nov 2026): the robustness check of the MR005 benchmark on the 7-DOF transient (closed-loop preview
% driver, transient tyre loads, toe vs travel, the dampers) instead of the QSS the optimisation used - the QSS is ~10 %
% optimistic on autocross (MR004: 65.41 vs 72.12 s) and blind to toe / damping, so a design that only wins on the QSS is
% not a win. Same Tmin, same courses. Endurance takes the autocross ratio (same course style; a 22-lap transient is hours
% while the MEX is blocked). env MR005_REAL = MR005 | MR005dyno (MR005 on the measured TTX25 curve picked in stage 4) |
% MR002E | MR003 | MR004 (the earlier cars with the built-up unsprung model, no frame feedback). Writes reports/MR005/realism_<car>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); out = fullfile(root, 'reports', 'MR005');
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
nm = getenv('MR005_REAL'); fprintf('MR005 realism %s start %s\n', nm, datestr(now));
switch nm
    case 'MR005', c = carMR005();
    case 'MR005nf', c = carMR005(struct('frame', false));   % like-for-like with the earlier cars' realism runs (no frame feedback)
    case 'MR005dyno'
        c = carMR005(); S4 = load(fullfile(out, 'stage4_setup.mat'), 'damperPick');
        c.setup.damper.dynoDataPath = fullfile(root, 'kinematics', 'data', ['TTX25MkII_C12R12_' S4.damperPick{1} '.csv']);
        fprintf('measured damper curve: %s (front pick; rear pick %s)\n', S4.damperPick{1}, S4.damperPick{2});
    case 'MR002E', c = applyUnsprungModel(carMR002Eref());
    case 'MR003', c = applyUnsprungModel(carMR003());
    case 'MR004'      % MR004 v2 = its stage-3 frame-in-the-loop pick (front_car_trayC + rear_genericC), as in dev_mr005_bench
        o4 = fullfile(root, 'reports', 'MR004'); c = applyUnsprungModel(carMR004(struct('variant', 'tray', 'geometry', false, 'frame', false)));
        F = load(fullfile(o4, 'solve_front_car_trayC.mat')); Rr = load(fullfile(o4, 'solve_rear_genericC.mat'));
        c.geometry.hpFront = F.hp; c.geometry.hpRear = Rr.hp; c.geometry.wheelbaseBallJoint_mm = Rr.hp.lower.ballJoint0(1) - F.hp.lower.ballJoint0(1);
end
c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
[P, T] = mr003FsDirect(c, 'full', ctx, Vc, Tmin);
cf = bestArbMMM(aeroConfig(c, 'full')); Tt = T; ev = {'Acceleration', 'Skidpad', 'Autocross'};
for k = 1:3
    t0 = tic;
    try
        o = runEvent(cf, ev{k}, struct('model', 'transient', 'progress', @(f, m) [])); Tt(k) = o.res.lap_time;
        fprintf('%-12s QSS %.3f s, transient %.3f s (%+.1f %%) (%.0f s)\n', ev{k}, T(k), Tt(k), 100 * (Tt(k) / T(k) - 1), toc(t0));
    catch err
        fprintf('%-12s transient failed: %s\n', ev{k}, err.message);
    end
end
Tt(4) = T(4) * Tt(3) / T(3);
[Pt, per] = fsScore2027(Tt, Tmin); [Pq, perq] = fsScore2027(T, Tmin);
fprintf('%s QSS: %.2f pts %s | 7-DOF: %.2f pts %s (times %s)\n', nm, mean(Pq), mat2str(perq, 4), mean(Pt), mat2str(per, 4), mat2str(Tt, 5));
save(fullfile(out, sprintf('realism_%s.mat', nm)), 'nm', 'T', 'Tt', 'Pq', 'Pt', 'per', 'perq');
fprintf('REALISM %s DONE %s\n', nm, datestr(now));
