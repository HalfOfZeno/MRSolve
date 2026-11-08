% dev_mr005_stage1i (4 Nov 2026): MR005 step-1 surrogate. Same method as dev_mr003_stage1i (event-time GP over the five
% mass / layout inputs, FS 2027 D 9.1.1 scoring applied afterwards, 6-course autocross / endurance ensemble, ONE bar pair
% for all samples), with three changes:
%  1. the box covers the MR005 range: MR004 came out at 331 kg / 4066 N m/deg (free-free FE), outside the MR003 box
%     (295..325 kg, 1000..3200 N m/deg) - a GP extrapolates to its mean, so the old surface cannot rank MR005 stations
%  2. base car = MR002E + the built-up unsprung model (mass/unsprungModel.m), the MR005 unsprung budget
%  3. the MR003 ensemble context, calibration speed, bar pair and Tmin are REUSED (not re-drawn), so MR005 scores on the
%     same courses and rivals as every earlier car (like-for-like)
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); out = fullfile(root, 'reports', 'MR005');
if ~isfolder(out), mkdir(out); end
fprintf('MR005 stage 1i start %s\n', datestr(now));
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; arbFix = L.arbFix; aF = L.aF; aR = L.aR;
base = mr005Base();
lo = [0.36 0.285 300 1.525 1500]; hi = [0.50 0.335 345 1.700 5000];
names = {'frontFrac', 'cgH_m', 'mass_kg', 'wheelbase_m', 'K_NmPerDeg'};
t0 = tic; y = mr003SurrogateEvalTimes([0.42 0.31 330 1.60 4000], base, ctx, aF, aR, Vc, arbFix);
fprintf('smoke %.0f s: times %s ay %.3f\n', toc(t0), mat2str(y(1:4), 5), y(5));
if any(isnan(y(1:4))), error('evaluator failed'); end
try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 6); end, catch ME, fprintf('no pool: %s\n', ME.message); end
t0 = tic;
RS = responseSurface(@(x) mr003SurrogateEvalTimes(x, base, ctx, aF, aR, Vc, arbFix), lo, hi, struct('N', 90, 'nHold', 18, 'names', {names}, 'parallel', true));
fprintf('surface %.0f s, failed %d; quadratic R2 hold-out %s\n', toc(t0), RS.nFailed, mat2str(RS.R2hold, 4));
G = gpSurface(RS); fprintf('GP R2 hold-out %s, rmse %s\n', mat2str(G.R2hold, 4), mat2str(G.rmseHold, 3));
save(fullfile(out, 'stage1i_surface.mat'), 'RS', 'G', 'lo', 'hi', 'names', 'ctx', 'aF', 'aR', 'Vc', 'arbFix');
fprintf('STAGE1I DONE %s\n', datestr(now));
