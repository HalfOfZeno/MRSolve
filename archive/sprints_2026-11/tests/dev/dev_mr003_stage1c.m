% dev_mr003_stage1c (2 Nov 2026): MR003 STEP 1, final inputs (no hand assumptions):
%  - powertrain: rev limiter 14,400 rpm (end of the measured dyno curve), ideal slip (suite default; TC/LC = calibration hook)
%  - base layout: MR003_REF.STEP Percy (chassis/frameBaseMR003REF.m); stations dxD (hip X), dzH (hip Z), dFH, dMH, lean, gE, L, dd
%  - SES / regulation layer with sourced limits (rules/checkFrameRules.m), beam-FE frame mass + K
%  - wheelbase held at 1550 (the earlier SimSuite dimensions output); the free-wheelbase run is reported after the layout is saved
% Writes reports/MR003/stage1c_surface.mat, MR003_layout.mat, stage1c.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1c start %s\n', datestr(now));
cfg = {'none', 'front', 'full'};
base = carMR002Eref(); base.structure.compliance.model = 'rigid';
base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
if ~isfile(fullfile(out, 'stage1c_surface.mat')), ctx = eventPoints('context', aeroConfig(base, 'full'), struct('robust', struct('n', 0))); end
lo = [0.36 0.285 295 1.525 1000]; hi = [0.50 0.335 325 1.700 3200];
names = {'frontFrac', 'cgH_m', 'mass_kg', 'wheelbase_m', 'K_NmPerDeg'};
if ~isfile(fullfile(out, 'stage1c_surface.mat')), try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 6); end, catch ME, fprintf('no pool: %s\n', ME.message); end, end
sf = fullfile(out, 'stage1c_surface.mat');
if isfile(sf)                                                    % resume: the surface is the expensive part (6 min, 450 lap sims)
    Ls = load(sf); RS = Ls.RS; ctx = Ls.ctx; fprintf('surface reused from %s\n', sf);
else
    t0 = tic;
    RS = responseSurface(@(x) mr003SurrogateEval(x, base, ctx, cfg), lo, hi, struct('N', 120, 'nHold', 30, 'names', {names}, 'parallel', true));
    save(sf, 'RS', 'lo', 'hi', 'names', 'cfg', 'ctx');
end
fprintf('surface: failed %d; R2 hold-out %s, rmse %s pts, max err %s pts\n', RS.nFailed, mat2str(RS.R2hold, 4), mat2str(RS.rmseHold, 3), mat2str(RS.maxErrHold, 3));
B = frameBaseMR003REF();
[carC, RC] = optimizeFrameLayout(base, RS, struct('base', B, 'configs', {cfg}, 'fixedVars', struct('L', 1550), 'nStarts', 8));
fprintf('\n== MR003 layout (L 1550) ==\n'); fprintf('  %s\n', RC.lines{:});
fprintf('  FE frame: K_FE %.0f N m/deg (scaled K %.0f), tubes %.1f kg, frame row %.1f kg; Kfit R2 %.3f\n', RC.frameFE.K_NmPerDeg, carC.chassis.torsionalStiffness_NmPerDeg, RC.frameFE.mass_kg, ...
    carC.mass.components(strncmp({carC.mass.components.name}, 'Chassis frame', 13)).mass_kg, RC.Kfit.r2);
disp(RC.moves); disp(RC.rules(:, [1 2 3 4 6]));
car = carC; S = RC.S; R = RC;                                       %#ok<NASGU>
save(fullfile(out, 'MR003_layout.mat'), 'car', 'S', 'B', 'R');
fprintf('LAYOUT SAVED %s\n', datestr(now));
% direct lap-sim validation, MR002E vs MR003 layout (same assumptions)
val = nan(2, 3);
for q = 1:3
    val(1, q) = eventPoints('points', aeroConfig(base, cfg{q}), ctx);
    val(2, q) = eventPoints('points', aeroConfig(carC, cfg{q}), ctx);
end
disp(array2table(val, 'VariableNames', cfg, 'RowNames', {'MR002E', 'MR003_layout'}));
% free-wheelbase run, report only
[carA, RA] = optimizeFrameLayout(base, RS, struct('base', B, 'configs', {cfg}, 'nStarts', 8));
fprintf('\n== wheelbase free (report) ==\n'); fprintf('  %s\n', RA.lines{:});
vA = arrayfun(@(q) eventPoints('points', aeroConfig(carA, cfg{q}), ctx), 1:3);
fprintf('  direct points %s\n', mat2str(vA, 5));
save(fullfile(out, 'stage1c.mat'), 'RC', 'RA', 'val', 'vA', 'carC', 'carA', 'B');
fprintf('STAGE1C DONE %s\n', datestr(now));
