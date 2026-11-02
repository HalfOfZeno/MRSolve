% dev_mr003_stage1f (3 Nov 2026): MR003 step-1 response surface on the CALIBRATED lap model - QSS events with the lateral
% limit scaled per sample to the yaw-moment-diagram limit (lapsim/ayCalibration.m) - and the anti-roll bars as surrogate
% dimensions so every layout is scored at its own best setup. Same base, bench and assumptions as stage 1c.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1f start %s\n', datestr(now));
cfg = {'none', 'front', 'full'};
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
Ls = load(fullfile(out, 'stage1c_surface.mat')); ctx = Ls.ctx;              % same benchmark as every earlier comparison
R = carRegistry(); bnd = @(p) [R.lo(strcmp(R.path, p)), R.hi(strcmp(R.path, p))];
aF = bnd('setup.arbFront_NmPerDeg'); aR = bnd('setup.arbRear_NmPerDeg');
lo = [0.34 0.285 295 1.525 1000 aF(1) aR(1)]; hi = [0.50 0.335 325 1.700 3200 aF(2) aR(2)];
names = {'frontFrac', 'cgH_m', 'mass_kg', 'wheelbase_m', 'K_NmPerDeg', 'arbF', 'arbR'};
try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 6); end, catch ME, fprintf('no pool: %s\n', ME.message); end
t0 = tic;
RS = responseSurface(@(x) mr003SurrogateEvalCal(x, base, ctx, cfg), lo, hi, struct('N', 150, 'nHold', 36, 'names', {names}, 'parallel', true));
fprintf('calibrated surface %.0f s, failed %d; R2 fit %s, R2 hold-out %s, rmse %s pts, max err %s pts\n', toc(t0), RS.nFailed, mat2str(RS.R2, 4), mat2str(RS.R2hold, 4), mat2str(RS.rmseHold, 3), mat2str(RS.maxErrHold, 3));
disp(RS.interactions);
save(fullfile(out, 'stage1f_surface.mat'), 'RS', 'lo', 'hi', 'names', 'cfg', 'ctx');
fprintf('STAGE1F DONE %s\n', datestr(now));
