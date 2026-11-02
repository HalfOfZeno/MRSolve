% dev_mr003_stage1b (2 Nov 2026): MR003 STEP 1 on the team's MR003_REF.STEP Percy sketch
% (chassis/frameBaseMR003REF.m) using the response surface of dev_mr003_stage1 (reports/MR003/stage1_surface.mat).
% Variants: A wheelbase free; C wheelbase held at 1550 (the earlier SimSuite output). Direct lap-sim validation of
% MR002E, MR003_REF as drawn, A and C in every aero config. Writes reports/MR003/stage1b.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR003');
L = load(fullfile(out, 'stage1_surface.mat')); RS = L.RS; cfg = L.cfg; ctx = L.ctx;
fprintf('MR003 stage 1b start %s; surface R2 hold-out %s\n', datestr(now), mat2str(RS.R2hold, 4));
base = carMR002Eref(); base.structure.compliance.model = 'rigid';
base.powertrain.control = struct('tc', true, 'launch', true);
B = frameBaseMR003REF();
SREF = frameStations(B, struct('dd', 162)); RREF = checkFrameRules(SREF);
fprintf('\nMR003_REF as drawn (diff as MR002E, 162 behind the axle):\n'); disp(RREF.table(~RREF.table.pass, 1:6));
carREF = frameLayoutApply(base, B, SREF);
runs = {'A_free', struct(); 'C_L1550', struct('L', 1550)};
res = struct();
for k = 1:size(runs, 1)
    t1 = tic;
    [carK, RK] = optimizeFrameLayout(base, RS, struct('base', B, 'configs', {cfg}, 'fixedVars', runs{k, 2}, 'nStarts', 8));
    fprintf('\n== %s (%.0f s) ==\n', runs{k, 1}, toc(t1)); fprintf('  %s\n', RK.lines{:});
    fprintf('  FE frame: K_FE %.0f N m/deg (MR002E-scaled K %.0f), tubes %.1f kg; Kfit R2 %.3f\n', RK.frameFE.K_NmPerDeg, carK.chassis.torsionalStiffness_NmPerDeg, RK.frameFE.mass_kg, RK.Kfit.r2);
    disp(RK.moves); disp(RK.rules(:, [1 2 3 4 6]));
    res.(runs{k, 1}) = struct('car', carK, 'R', RK);
end
cars = {base, carREF, res.A_free.car, res.C_L1550.car}; labels = {'MR002E', 'MR003_REF', 'A_free', 'C_L1550'};
val = nan(numel(cars), numel(cfg)); tim = cell(size(val)); PP = cell(numel(cars), 1);
for i = 1:numel(cars)
    PP{i} = massProperties(cars{i});
    for q = 1:numel(cfg)
        [val(i, q), info] = eventPoints('points', aeroConfig(cars{i}, cfg{q}), ctx); tim{i, q} = info.times;
    end
    fprintf('%-10s ff %.3f h %.0f m %.1f K %.0f | points %s | full-aero [acc skid ax endLap] %s\n', labels{i}, PP{i}.frontFraction, ...
        1000 * PP{i}.cgHeight_m, PP{i}.total_kg, cars{i}.chassis.torsionalStiffness_NmPerDeg, mat2str(val(i, :), 5), mat2str(tim{i, 3}, 5));
end
V = array2table(val, 'VariableNames', cfg, 'RowNames', labels); disp(V);
save(fullfile(out, 'stage1b.mat'), 'res', 'V', 'tim', 'labels', 'PP', 'B', 'SREF', 'RREF', 'carREF');
fprintf('STAGE1B DONE %s\n', datestr(now));
