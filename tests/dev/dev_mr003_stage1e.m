% dev_mr003_stage1e (2 Nov 2026): stage-1 layout re-solve after the engine / diff clearance and access rows were added
% (MH legs, rear rails, harness bar from the engine envelope + 15 mm; diff sprocket / flanges). Reuses stage1c_surface.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
Ls = load(fullfile(out, 'stage1c_surface.mat')); RS = Ls.RS; ctx = Ls.ctx; cfg = Ls.cfg;
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
B = frameBaseMR003REF();
old = load(fullfile(out, 'MR003_layout.mat'));
[c, R] = optimizeFrameLayout(base, RS, struct('base', B, 'configs', {cfg}, 'fixedVars', struct('L', 1550), 'nStarts', 8));
fprintf('\n== MR003 layout, engine/diff clearance (L 1550) ==\n'); fprintf('  %s\n', R.lines{:});
fprintf('  FE frame: K_FE %.0f, tubes %.1f kg\n', R.frameFE.K_NmPerDeg, R.frameFE.mass_kg);
disp(R.rules(:, [1 2 3 4 6])); disp(R.moves);
p = arrayfun(@(q) eventPoints('points', aeroConfig(c, cfg{q}), ctx), 1:3);
fprintf('direct points %s (previous layout %s)\n', mat2str(p, 5), mat2str(arrayfun(@(q) eventPoints('points', aeroConfig(old.car, cfg{q}), ctx), 1:3), 5));
fprintf('FH X %.2f -> %.2f, MH X %.2f -> %.2f, lean %.2f -> %.2f, hip %s -> %s\n', old.S.fh.x, R.S.fh.x, old.S.mh.x, R.S.mh.x, old.S.mh.lean, R.S.mh.lean, mat2str(old.S.driver.hip, 5), mat2str(R.S.driver.hip, 5));
movefile(fullfile(out, 'MR003_layout.mat'), fullfile(out, 'MR003_layout_preclear.mat'));
car = c; S = R.S; save(fullfile(out, 'MR003_layout.mat'), 'car', 'S', 'B', 'R', 'p');
run(fullfile(root, 'tests', 'dev', 'dev_mr003_stations.m'));
fprintf('STAGE1E DONE %s\n', datestr(now));
