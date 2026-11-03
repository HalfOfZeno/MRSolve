% dev_mr003_stage1g (3 Nov 2026): MR003 STEP 1 on the calibrated model (stage1h_surface.mat: ARB solved inside every
% sample, so each layout is scored at its own best setup): stations + free components, with the SES / regulation layer incl. the T.1.1 / T.1.2 cockpit templates and the CAD engine / diff
% clearances. Wheelbase held at 1550. Main Hoop lean: free run, then held at 8 and 9 deg; the lowest lean within the
% SimSuite tie threshold (0.03 % of the points, MR003_Handoff 6.6) is kept (most rule margin). Direct validation of every
% candidate on the calibrated lap model. Writes MR003_layout.mat (old one kept as MR003_layout_qss.mat), stations file.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
L = load(fullfile(out, 'stage1h_surface.mat')); RS = L.RS; cfg = L.cfg; ctx = L.ctx;
% Regime trim (data, stage 1h): below 36 % front every sample is limit-oversteer-bound even at its best ARB (none-aero points
% ~330-360 vs 440-483 above; front-aero bimodal 230-400) - a separate regime that no smooth surrogate spans and that holds no
% optimum. The surrogate is refit on frontFrac >= 0.36 (lower box edge = an optimiser constraint via the box limits).
% Hold-out on the trimmed set (3 Nov): GP R2 0.963 / 0.923 / 0.980, rmse 3.2 / 9.4 / 3.0 pts; quadratic 0.963 / 0.703 / 0.970.
ffMin = 0.36; f = RS.X(:, 1) >= ffMin; h = RS.Xh(:, 1) >= ffMin;
RS.X = RS.X(f, :); RS.Y = RS.Y(f, :); RS.Xh = RS.Xh(h, :); RS.Yh = RS.Yh(h, :); RS.lo(1) = ffMin;
lq = RS.lo; hq = RS.hi; Uq = @(x) 2 * (x - lq) ./ (hq - lq) - 1; Fq = @(x) x2fx(Uq(x), 'quadratic');
bq = Fq(RS.X) \ RS.Y; eq = Fq(RS.Xh) * bq - RS.Yh;
RS.predict = @(x) Fq(x) * bq; RS.beta = bq; RS.R2hold = 1 - sum(eq.^2) ./ sum((RS.Yh - mean(RS.Yh)).^2); RS.rmseHold = sqrt(mean(eq.^2));
fprintf('trimmed to frontFrac >= %.2f: %d fit + %d hold-out samples\n', ffMin, sum(f), sum(h));
G = gpSurface(RS);                                   % quadratic vs Gaussian process: keep the one with the better worst-config hold-out
fprintf('hold-out R2 quadratic %s | GP %s\n', mat2str(RS.R2hold, 3), mat2str(G.R2hold, 3));
if min(G.R2hold) > min(RS.R2hold), RS = G; fprintf('using the GP surrogate\n'); end
fprintf('MR003 stage 1g start %s; calibrated surface R2 hold-out %s rmse %s\n', datestr(now), mat2str(RS.R2hold, 4), mat2str(RS.rmseHold, 3));
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
B = frameBaseMR003REF();
[pE, ~, AE] = mr003CalPoints(base, cfg, ctx); fprintf('MR002E (calibrated, own best ARB per config %s): %s mean %.2f\n', mat2str(round(AE)), mat2str(pE, 5), mean(pE));
runs = {'free', struct('L', 1550); 'lean8', struct('L', 1550, 'lean', 8); 'lean9', struct('L', 1550, 'lean', 9)};
res = struct(); best = -inf;
for k = 1:size(runs, 1)
    t1 = tic;
    [c, R] = optimizeFrameLayout(base, RS, struct('base', B, 'configs', {cfg}, 'fixedVars', runs{k, 2}, 'nStarts', 8));
    [p, ~, A] = mr003CalPoints(c, cfg, ctx); c.setup.arbFront_NmPerDeg = A(end, 1); c.setup.arbRear_NmPerDeg = A(end, 2);
    fprintf('\n== %s (%.0f s) ==\n', runs{k, 1}, toc(t1)); fprintf('  %s\n', R.lines{:});
    fprintf('  best ARB F/R per config %s (car keeps full-aero %.0f / %.0f); direct calibrated points %s mean %.3f\n', mat2str(round(A)), c.setup.arbFront_NmPerDeg, c.setup.arbRear_NmPerDeg, mat2str(p, 6), mean(p));
    bad = R.rules(~R.rules.pass, 1:2); if ~isempty(bad), disp(bad); end
    res.(runs{k, 1}) = struct('car', c, 'R', R, 'p', p, 'A', A); best = max(best, mean(p));
end
tie = 3e-4 * best; pick = 'free'; lean = res.free.R.S.mh.lean;
for k = 1:size(runs, 1)
    n = runs{k, 1}; if mean(res.(n).p) >= best - tie && res.(n).R.S.mh.lean < lean, pick = n; lean = res.(n).R.S.mh.lean; end
end
fprintf('\nPICK %s (lean %.2f): mean %.3f vs best %.3f (tie %.3f pts)\n', pick, lean, mean(res.(pick).p), best, tie);
disp(res.(pick).R.rules(:, [1 2 3 4 6])); disp(res.(pick).R.moves);
if isfile(fullfile(out, 'MR003_layout.mat')), copyfile(fullfile(out, 'MR003_layout.mat'), fullfile(out, 'MR003_layout_qss.mat')); end
car = res.(pick).car; S = res.(pick).R.S; R = res.(pick).R; p = res.(pick).p;  %#ok<NASGU>
save(fullfile(out, 'MR003_layout.mat'), 'car', 'S', 'B', 'R', 'p');
save(fullfile(out, 'stage1g.mat'), 'res', 'pick', 'pE', 'AE');
run(fullfile(root, 'tests', 'dev', 'dev_mr003_stations.m'));
fprintf('STAGE1G DONE %s\n', datestr(now));
