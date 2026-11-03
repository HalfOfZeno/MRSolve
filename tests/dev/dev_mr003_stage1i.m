% dev_mr003_stage1i (3 Nov 2026): MR003 step-1 surrogate, re-targeted (user, 3 Nov): FS Alpe Adria scoring + FULL aero.
% Changes vs stage 1h: (1) full aero only (no-aero kept as a direct robustness check at the end); (2) the surrogate stores
% EVENT TIMES, so the FS formulas (or any rulebook) are applied afterwards; (3) Autocross / Endurance as the mean over a
% 6-course rule ensemble (pointsContext robust.n = 6) instead of the single example layouts; (4) grip calibration at three
% speeds = the 10 / 50 / 90 % time-weighted cornering speeds of the bench car's endurance lap (|lat g| > half its max).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1i start %s\n', datestr(now));
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
R = carRegistry(); bnd = @(p) [R.lo(strcmp(R.path, p)), R.hi(strcmp(R.path, p))];
aF = bnd('setup.arbFront_NmPerDeg'); aR = bnd('setup.arbRear_NmPerDeg');
bf = aeroConfig(base, 'full');
t0 = tic; ctx = eventPoints('context', bf, struct('robust', struct('n', 6))); fprintf('ensemble context %.0f s\n', toc(t0));
r = runEvent(bf, 'Endurance', struct('progress', @(f, m) [])); s = r.res;
cor = abs(s.lat_g) > 0.5 * max(abs(s.lat_g)); w = s.dt(cor); v = s.V(cor); [v, o] = sort(v); cw = cumsum(w(o)) / sum(w);
[cw, iu] = unique(cw); Vc = interp1(cw, v(iu), [0.1 0.5 0.9]); fprintf('calibration speeds (10/50/90 %% cornering time): %s m/s\n', mat2str(Vc, 3));
lo = [0.36 0.285 295 1.525 1000]; hi = [0.50 0.335 325 1.700 3200];      % frontFrac floor 0.36: stage-1h regime trim
names = {'frontFrac', 'cgH_m', 'mass_kg', 'wheelbase_m', 'K_NmPerDeg'};
t0 = tic; y = mr003SurrogateEvalTimes([0.42 0.31 310 1.6 2000], base, ctx, aF, aR, Vc);
fprintf('smoke %.0f s: times %s ay %.3f ARB %s\n', toc(t0), mat2str(y(1:4), 5), y(5), mat2str(round(y(6:7))));
if any(isnan(y)), error('evaluator failed'); end
try, p = gcp('nocreate'); if isempty(p), parpool('Processes', 6); end, catch ME, fprintf('no pool: %s\n', ME.message); end
t0 = tic;
RS = responseSurface(@(x) mr003SurrogateEvalTimes(x, base, ctx, aF, aR, Vc), lo, hi, struct('N', 80, 'nHold', 24, 'names', {names}, 'parallel', true));
fprintf('surface %.0f s, failed %d; quadratic R2 hold-out %s\n', toc(t0), RS.nFailed, mat2str(RS.R2hold, 4));
G = gpSurface(RS); fprintf('GP R2 hold-out %s, rmse %s\n', mat2str(G.R2hold, 4), mat2str(G.rmseHold, 3));
save(fullfile(out, 'stage1i_surface.mat'), 'RS', 'G', 'lo', 'hi', 'names', 'ctx', 'aF', 'aR', 'Vc');
fprintf('STAGE1I DONE %s\n', datestr(now));
