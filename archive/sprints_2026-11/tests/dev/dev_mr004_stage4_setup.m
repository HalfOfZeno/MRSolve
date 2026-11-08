% dev_mr004_stage4_setup (4 Nov 2026, copy of dev_mr003_stage4_setup, AFTER the CAD package): per-event setups for MR004 (opt/perEventSetup.m) on the FS
% objective, the setup sheet and the adjustment ranges the hardware must cover (ARB, camber shims, toe). Not on the CAD
% critical path: run once stage 3 has written the CAD export.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR004'); o3 = fullfile(root, 'reports', 'MR003');
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin', 'TE'); Tmin = J.Tmin;
car3 = carMR004(); car3.structure.compliance.model = 'rigid'; car3.powertrain.engine.redline_rpm = 14400;
if isfield(car3.powertrain, 'control'), car3.powertrain = rmfield(car3.powertrain, 'control'); end
c = aeroConfig(car3, 'full');
[T, S] = perEventSetup(c, ctx); [P, per] = fsScore2027(T, Tmin);
fprintf('per-event setups: times %s -> FS points %.2f %s\n', mat2str(T, 5), P, mat2str(per, 4)); disp(S);
writetable(S, fullfile(out, 'MR004_setup_sheet.csv'), 'WriteRowNames', true);
save(fullfile(out, 'stage4_setup.mat'), 'T', 'S', 'P', 'per');
fprintf('STAGE4 DONE %s\n', datestr(now));
