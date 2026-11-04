% dev_mr005_bench (4 Nov 2026): the LIKE-FOR-LIKE half of the MR005 benchmark - an earlier car under the MR005 assumptions:
% the same scorer (tests/dev/mr005Score: FS 2027, full aero, the MR003 ensemble + FSG26 Tmin), the built-up unsprung model
% with the car's real tyre (Hoosier 20.0x7.5-13 R35B, 5.44 kg), the real spring catalogue, and its OWN frame members sized
% by the same optimiser on its own frame, loads and rule classes (tests/dev/mr005Frame: FS 2027 classes, own kerb strike,
% 1100 km lap-spectrum fatigue). 'As designed' = the same scorer on the car as its own package left it.
% env MR005_BENCH = MR002E | MR003 | MR004.  Writes reports/MR005/bench_<car>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o3 = fullfile(root, 'reports', 'MR003'); o4 = fullfile(root, 'reports', 'MR004');
nm = getenv('MR005_BENCH'); fprintf('MR005 bench %s start %s\n', nm, datestr(now));
switch nm
    case 'MR002E'
        c0 = carMR002Eref(); B = frameBaseMR002E(); S = frameStations(B, struct('dd', B.diff.x - B.L0));
    case 'MR003'
        c0 = carMR003(); Ly = load(fullfile(o3, 'MR003_layout.mat')); S = Ly.S; B = Ly.B;
    case 'MR004'
        % MR004 v2 = the frame-in-the-loop pick of its stage 3 (front_car_trayC + rear_genericC) on its tray layout
        c0 = carMR004(struct('variant', 'tray', 'geometry', false, 'frame', false));
        F = load(fullfile(o4, 'solve_front_car_trayC.mat')); Rr = load(fullfile(o4, 'solve_rear_genericC.mat'));
        c0.geometry.hpFront = F.hp; c0.geometry.hpRear = Rr.hp;
        c0.geometry.wheelbaseBallJoint_mm = Rr.hp.lower.ballJoint0(1) - F.hp.lower.ballJoint0(1);
        Ly = load(fullfile(o3, 'MR004tray_layout.mat')); S = Ly.S; B = Ly.B;
end
if isfield(c0, 'derived'), c0 = rmfield(c0, 'derived'); end
t0 = tic; Pd = mr005Score(c0); fprintf('%s as designed (its own package): %.2f FS points, %.1f kg (%.0f s)\n', nm, Pd, c0.mass.total_kg, toc(t0));
cu = applyUnsprungModel(c0); Pu = mr005Score(cu); fprintf('%s + unsprung model (real tyre): %.2f FS points, %.1f kg\n', nm, Pu, cu.mass.total_kg);
vf = fullfile(out, sprintf('bench_%s_variables.txt', nm));
try
    exportFrameVariables(cu, S, B, vf);
    [R, cF, Pl, info] = mr005Frame(cu, vf, struct('score', @mr005Score));
    fprintf('%s LIKE-FOR-LIKE (unsprung model + own frame by the MR005 method): %.2f FS points, %.1f kg car, %.2f kg tubes, K %.0f, stuck %d\n', ...
        nm, Pl, cF.mass.total_kg, R.mass_kg, R.Kcar_NmPerDeg, numel(R.stuck));
    info = rmfield(info, 'FM');
catch err
    fprintf('%s frame failed: %s\n', nm, getReport(err, 'extended', 'hyperlinks', 'off')); R = []; Pl = NaN; info = struct(); cF = cu;
end
mass = [c0.mass.total_kg, cu.mass.total_kg, cF.mass.total_kg];
save(fullfile(out, sprintf('bench_%s.mat', nm)), 'nm', 'Pd', 'Pu', 'Pl', 'R', 'info', 'mass');
fprintf('BENCH %s DONE %s\n', nm, datestr(now));
