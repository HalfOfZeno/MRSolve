% dev_mr003_stage1 (2 Nov 2026): MR003 STEP 1 - frame stations and CoM.
%  1. reference = MR002E as built (car/carMR002Eref.m): CAD masses, K 2302, rigid links
%     (rank geometry without the compliance artefact), TC + LC on (MaxxECU plan)
%  2. response surface of event points over [ff h m L K] x {none, front, full} aero (LHS + quadratic, hold-out)
%  3. optimizeFrameLayout: stations + free components, SES/regulation layer as a hard constraint
%  4. direct lap-sim validation of the optimum vs MR002E in every aero config
% Writes reports/MR003/stage1.mat. Long: run with job_mr003_stage1.bat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR003'); if ~isfolder(out), mkdir(out); end
fprintf('MR003 stage 1 start %s\n', datestr(now));
cfg = {'none', 'front', 'full'};
base = carMR002Eref(); base.structure.compliance.model = 'rigid';
base.powertrain.control = struct('tc', true, 'launch', true);
P0 = massProperties(base);
fprintf('reference MR002E: ff %.3f h %.0f mm m %.1f kg Izz %.1f K %g\n', P0.frontFraction, 1000 * P0.cgHeight_m, P0.total_kg, P0.Izz_kgm2, base.chassis.torsionalStiffness_NmPerDeg);
ctx = eventPoints('context', aeroConfig(base, 'full'), struct('robust', struct('n', 0)));
fprintf('bench: %s\n', ctx.bench.source);
lo = [0.36 0.290 295 1.525 1500]; hi = [0.50 0.335 325 1.700 3200];
names = {'frontFrac', 'cgH_m', 'mass_kg', 'wheelbase_m', 'K_NmPerDeg'};
try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 6); end, catch ME, fprintf('no pool: %s\n', ME.message); end
t0 = tic;
RS = responseSurface(@(x) mr003SurrogateEval(x, base, ctx, cfg), lo, hi, struct('N', 120, 'nHold', 30, 'names', {names}, 'parallel', true));
fprintf('surface: %.0f s, %d failed samples\n', toc(t0), RS.nFailed);
fprintf('R2 fit %s  R2 hold-out %s  rmse hold-out %s pts  max err %s pts\n', mat2str(RS.R2, 4), mat2str(RS.R2hold, 4), mat2str(RS.rmseHold, 3), mat2str(RS.maxErrHold, 3));
disp(RS.interactions);
save(fullfile(out, 'stage1_surface.mat'), 'RS', 'lo', 'hi', 'names', 'cfg', 'ctx');
% --- 3. stations ---------------------------------------------------------------
B = frameBaseMR002E();
runs = {'A_free', struct(); 'B_lean8p5', struct('lean', 8.5); 'C_L1550', struct('L', 1550)};
res = struct();
for k = 1:size(runs, 1)
    t1 = tic;
    [carK, RK] = optimizeFrameLayout(base, RS, struct('configs', {cfg}, 'fixedVars', runs{k, 2}, 'nStarts', 6));
    fprintf('\n== %s (%.0f s) ==\n', runs{k, 1}, toc(t1)); fprintf('  %s\n', RK.lines{:});
    disp(RK.moves);
    res.(runs{k, 1}) = struct('car', carK, 'R', RK);
end
RA = res.A_free.R; disp(RA.rules);
% --- 4. direct validation (component mode, full lap sim) -------------------------
val = nan(numel(fieldnames(res)) + 1, numel(cfg)); tim = cell(size(val));
cars = [{base}, cellfun(@(f) res.(f).car, fieldnames(res)', 'UniformOutput', false)];
labels = [{'MR002E'}, fieldnames(res)'];
for i = 1:numel(cars)
    for q = 1:numel(cfg)
        c = aeroConfig(cars{i}, cfg{q});
        [val(i, q), info] = eventPoints('points', c, ctx); tim{i, q} = info.times;
    end
    fprintf('%-10s points %s   full-aero times %s\n', labels{i}, mat2str(val(i, :), 5), mat2str(tim{i, 3}, 5));
end
V = array2table(val, 'VariableNames', cfg, 'RowNames', labels);
disp(V);
save(fullfile(out, 'stage1.mat'), 'res', 'V', 'tim', 'labels', 'RS', 'base', 'ctx', 'B');
fprintf('STAGE1 DONE %s\n', datestr(now));
