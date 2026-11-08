% dev_mr002_revD_geomcmp (2 Nov 2026): geometry ranking that does not lean on one assumption. Four rear geometries (original, rev C, rev D a, rev D b; front frozen)
% x compliance model (derived / rigid) x mass table (as shipped / CAD-informed frame, driver, engine, diff). Read-only; writes tests/results/mr002_revD_geomcmp.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
Bc = load(fullfile(root, 'reports', 'MR002_tab', 'MR002_tab_rear.mat'));
Ba = load(fullfile(root, 'reports', 'MR002_revD', 'MR002_revD_rear_a.mat'));
Bb = load(fullfile(root, 'reports', 'MR002_revD', 'MR002_revD_rear_b.mat'));
gn = {'original', 'rev C', 'rev D a', 'rev D b'}; Bs = {Bc, Ba, Bb}; mtn = {'ship', 'CAD'}; cmn = {'derived', 'rigid'}; cars = cell(1, 4); cars{1} = carMR002();
for k = 2:4
    c = carMR002(); c.chassis.rearPostX_mm = 1720; c.geometry.hpRear = Bs{k - 1}.hpRear;
    c.geometry.wheelbaseBallJoint_mm = c.geometry.hpRear.lower.ballJoint0(1) - c.geometry.hpFront.lower.ballJoint0(1); cars{k} = c;
end
CAD = {'Chassis frame', 32.8, 841, 384; 'Driver', 75, 813, 444; 'Engine + gearbox', 58, 1385, 270; 'Differential', 8, 1712, 255.8};
T = nan(4, 2, 2, 4); lab = {};
for k = 1:4
    for mt = 1:2
        for cm = 1:2
            c = cars{k};
            if mt == 2
                C = c.mass.components;
                for q = 1:size(CAD, 1), i = find(startsWith({C.name}, CAD{q, 1}), 1); C(i).mass_kg = CAD{q, 2}; C(i).x_mm = CAD{q, 3}; C(i).z_mm = CAD{q, 4}; end
                c.mass.components = C; c.mass.driver_kg = 75;
            end
            if cm == 2, c.structure.compliance.model = 'rigid'; end
            c = carRederiveTotals(c); c = carDerive(c, 'full');
            R = runAllEvents(c, struct(), struct('progress', @(f, m) []));
            T(k, mt, cm, :) = [R.accel.res.lap_time, R.skidpad.res.lap_time, R.autocross.res.lap_time, R.endurance.res.lap_time];
            fprintf('%-9s mass %-4s links %-7s  accel %.4f skidpad %.4f autocross %.3f endurance_lap %.3f\n', gn{k}, mtn{mt}, cmn{cm}, squeeze(T(k, mt, cm, :)));
        end
    end
end
save(fullfile(root, 'tests', 'results', 'mr002_revD_geomcmp.mat'), 'T', 'gn');
fprintf('GEOMCMP DONE\n');
