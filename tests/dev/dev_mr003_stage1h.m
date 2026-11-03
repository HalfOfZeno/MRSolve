% dev_mr003_stage1h (3 Nov 2026): MR003 step-1 response surface on the CALIBRATED lap model with the anti-roll bars solved
% inside every sample (bestArbMMM) instead of being surrogate dimensions. Stage 1f (ARB as inputs) had hold-out R2
% [0.32 0.36 0.74]: the trimmed limit has a limit-oversteer cliff in the ARB plane that no smooth surrogate can fit.
% Rev 2 (3 Nov 03:45): bestArbMMM starts from a 3x3 box scan (rev 1 stalled on the oversteer plateau; hold-out R2 0.45/0.19/0.64).
% Inputs: front fraction, CG height, total mass, wheelbase, torsional K (same box and benchmark ctx as 1c / 1f).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1h start %s\n', datestr(now));
cfg = {'none', 'front', 'full'};
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
Ls = load(fullfile(out, 'stage1c_surface.mat')); ctx = Ls.ctx;
R = carRegistry(); bnd = @(p) [R.lo(strcmp(R.path, p)), R.hi(strcmp(R.path, p))];
aF = bnd('setup.arbFront_NmPerDeg'); aR = bnd('setup.arbRear_NmPerDeg');
lo = [0.34 0.285 295 1.525 1000]; hi = [0.50 0.335 325 1.700 3200];
names = {'frontFrac', 'cgH_m', 'mass_kg', 'wheelbase_m', 'K_NmPerDeg'};
t0 = tic; ps = mr003SurrogateEvalArb([0.39631 0.31763 320.41403 1.55742 1037.76596], base, ctx, cfg(2), aF, aR);   % rev-1 stall case
fprintf('smoke: rev-1 stalled sample, front aero, own ARB: %.2f pts (rev 1 had 221.7; neighbours ~390-410), %.0f s\n', ps, toc(t0));
if isnan(ps) || ps < 300, error('ARB search still stalls - stop'); end
try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 6); end, catch ME, fprintf('no pool: %s\n', ME.message); end
t0 = tic;
RS = responseSurface(@(x) mr003SurrogateEvalArb(x, base, ctx, cfg, aF, aR), lo, hi, struct('N', 80, 'nHold', 24, 'names', {names}, 'parallel', true));
fprintf('surface %.0f s, failed %d; R2 fit %s, R2 hold-out %s, rmse %s pts, max err %s pts\n', toc(t0), RS.nFailed, mat2str(RS.R2, 4), mat2str(RS.R2hold, 4), mat2str(RS.rmseHold, 3), mat2str(RS.maxErrHold, 3));
disp(RS.interactions);
save(fullfile(out, 'stage1h_surface.mat'), 'RS', 'lo', 'hi', 'names', 'cfg', 'ctx', 'aF', 'aR');
fprintf('STAGE1H DONE %s\n', datestr(now));
