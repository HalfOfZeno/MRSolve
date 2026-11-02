% dev_mr002_revD_final (2 Nov 2026): the FINAL optimisation check of the whole MR002 rev D geometry on the CAD-informed mass table.
% Env MR002_MODE = 'rear' | 'front' | 'layout'.  Accepted car = front frozen from carMR002, rear = rev D variant b, mass = shipped table with the CAD rows
% (frame 32.8 kg @ X841 Z384, driver 75 kg @ X813 Z444, engine 58 kg @ X1385 Z270, diff 8 kg @ X1712 Z255.8).
%   rear   : re-optimise the rear corner from the accepted geometry inside the SAME tab / leaned-hoop boxes; reports the headroom (kinematics + lap time)
%   front  : same for the front corner inside the front hoop boxes
%   layout : mass/optimizeMassLayout with the CAD-fixed rows held -> where the free components should sit, and what it buys
% Read-only apart from tests/results/mr002_revD_final_<mode>.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
mode = getenv('MR002_MODE'); if isempty(mode), mode = 'rear'; end
Bb = load(fullfile(root, 'reports', 'MR002_revD', 'MR002_revD_rear_b.mat'));
car = carMR002(); car.chassis.rearPostX_mm = 1720; car.geometry.hpRear = Bb.hpRear;
car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
CAD = {'Chassis frame', 32.8, 841, 384; 'Driver', 75, 813, 444; 'Engine + gearbox', 58, 1385, 270; 'Differential', 8, 1712, 255.8};
C = car.mass.components;
for q = 1:size(CAD, 1), i = find(startsWith({C.name}, CAD{q, 1}), 1); C(i).mass_kg = CAD{q, 2}; C(i).x_mm = CAD{q, 3}; C(i).z_mm = CAD{q, 4}; C(i).tag = 'CAD'; end
car.mass.components = C; car.mass.driver_kg = 75; car = carRederiveTotals(car);
ev = @(c) evalCar(c);
t0 = ev(car); fprintf('MODE %s  accepted car: front %.1f %%  h_cg %.1f mm  times %s\n', mode, 100 * car.mass.frontFraction, 1000 * car.mass.cgHeight_m, mat2str(t0, 5));
prog = @(m) fprintf('  %s\n', m);
switch mode
    case 'rear'
        YR = 255; R = 12.7; band = [YR + R + 8, YR + R + 25]; MHXB = 1238.9; MHLEAN = 8.5; mhx = @(z) MHXB + (z - 82.7) * tand(MHLEAN);
        car.chassis.mainHoopHalfWidth_mm = YR; xp = 1720; sis = car.chassis.sisBand_mm; base = car.chassis.hoopBaseBand_mm; zs = car.chassis.halfShaftZ_mm;
        rp0 = rankedParams(car, 'rear'); hgt = [rp0.sisFloorHeight, rp0.sisFloorHeight + rp0.sisHeight];
        car.chassis.cornerBoxRear_mm = struct('upper_mf', [mhx(sis(1)) band(1) sis(1); mhx(sis(2)) band(2) sis(2)], 'lower_mf', [mhx(base(1)) band(1) base(1); mhx(base(2)) band(2) base(2)], ...
            'upper_mr', [xp band(1) zs + 60; xp band(2) 420], 'lower_mr', [xp band(1) 83; xp band(2) zs - 60], 'tie_inner', [1450 band(1) hgt(1); 1550 band(2) hgt(2)]);
        axle = 'rear';
    case 'front'
        axle = 'front';
    case 'ksweep'
        Kl = [900 1200 1600 2302 3000 4000 6000 inf]; Tk = nan(numel(Kl), 4); LL = nan(numel(Kl), 1);
        for q = 1:numel(Kl)
            c = car; c.chassis.torsionalStiffness_NmPerDeg = Kl(q); Tk(q, :) = ev(c);
            cd = carDerive(carRederiveTotals(c), 'full'); LL(q) = cd.derived.LLTD_front; Kf = cd.derived.KphiFront_NmPerDeg; Kr = cd.derived.KphiRear_NmPerDeg;
            cc0 = cd.derived.chassisCompliance;
            fprintf('Kc %6g N m/deg  LLTD_front(derived) %.4f  Kf %.0f Kr %.0f  LLTD_rigid %.4f  Kc/(Kf+Kr) %.2f  times %s\n', Kl(q), LL(q), Kf, Kr, getfield_or(cc0, 'LLTD_rigid', NaN), Kl(q) / (Kf + Kr), mat2str(Tk(q, :), 5));
        end
        save(fullfile(root, 'tests', 'results', 'mr002_revD_final_ksweep.mat'), 'Kl', 'Tk', 'LL'); fprintf('FINAL ksweep DONE\n'); return
    case 'layout'
        fixed = {'Front wing', 'Rear wing', 'Chassis frame', 'Driver', 'Engine + gearbox', 'Differential, sprockets, mounts', 'Seat, pedals, controls', 'Brake hydraulics, pedal box', 'Undertray, sidepods, bodywork', 'Suspension links, rockers, dampers'};   % held = fixed by the CAD (full names: optimizeMassLayout matches by prefix of the ENVELOPE name)
        [cL, RL] = optimizeMassLayout(car, struct('fixed', {fixed}, 'frontFrac', 0.36:0.03:0.48, 'cgH', 0.26:0.03:0.35));
        disp(RL.moves); fprintf('%s\n', RL.lines{:});
        tL = ev(cL); fprintf('LAYOUT result: front %.1f %%  h_cg %.1f mm  times %s  (accepted %s)\n', 100 * cL.mass.frontFraction, 1000 * cL.mass.cgHeight_m, mat2str(tL, 5), mat2str(t0, 5));
        save(fullfile(root, 'tests', 'results', 'mr002_revD_final_layout.mat'), 'cL', 'RL', 't0', 'tL'); fprintf('FINAL layout DONE\n'); return
end
rp = rankedParams(car, axle); hp0 = car.geometry.(['hp' upper(axle(1)) axle(2:end)]);
c0 = hpToCorner(hp0, rp, axle); [d0, ~] = evaluateCornerR(c0, rp);
tt = tic; [hpN, RR] = optimizeCornerRanked(car, axle, struct('seed', 'car', 'nStarts', 6, 'stages', 'both', 'progress', prog));
fprintf('%s re-optimisation done in %.0f s: feasible %d gMax %.3f\n', axle, toc(tt), RR.feasible, RR.gMax);
c1 = hpToCorner(hpN, rp, axle); [d1, ~] = evaluateCornerR(c1, rp);
fn = fieldnames(d0); fprintf('\nmetric                 accepted    re-optimised     delta\n');
for k = 1:numel(fn), if isnumeric(d0.(fn{k})) && isscalar(d0.(fn{k})), fprintf('%-18s %11.4f %11.4f %11.4f\n', fn{k}, d0.(fn{k}), d1.(fn{k}), d1.(fn{k}) - d0.(fn{k})); end, end
cc = car; cc.geometry.(['hp' upper(axle(1)) axle(2:end)]) = hpN;
if strcmp(axle, 'rear'), cc.geometry.wheelbaseBallJoint_mm = hpN.lower.ballJoint0(1) - cc.geometry.hpFront.lower.ballJoint0(1); end
t1 = ev(cc); fprintf('LAP TIMES accepted %s\n          re-optimised %s\n          delta %s (%s %%)\n', mat2str(t0, 5), mat2str(t1, 5), mat2str(t1 - t0, 3), mat2str(100 * (t1 - t0) ./ t0, 3));
dh = hpN; save(fullfile(root, 'tests', 'results', ['mr002_revD_final_' mode '.mat']), 'hpN', 'RR', 'd0', 'd1', 't0', 't1', 'hp0');
fprintf('FINAL %s DONE\n', mode);

function t = evalCar(c)
c = carRederiveTotals(c); c = carDerive(c, 'full');
R = runAllEvents(c, struct(), struct('progress', @(f, m) []));
t = [R.accel.res.lap_time, R.skidpad.res.lap_time, R.autocross.res.lap_time, R.endurance.res.lap_time];
end
