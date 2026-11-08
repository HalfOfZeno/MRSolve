% dev_mr003_stage1g2 (3 Nov 2026): finish MR003 STEP 1 from the stage-1g FREE run (read from its log) instead of the held
% lean 8 / 9 re-optimisations. Lean only enters the lap model through hoop mass/CG and K (QSS scan: 8 vs 9 deg = 0.09 pts,
% 0.02 %, inside the 0.03 % tie), so it is decided by rule margin: the LOWEST lean (most F.5.8.3 margin) whose predicted
% mean points stay within the tie of the free optimum, all other stations held, MH base X (dMH) and the free components
% re-solved (bisection to 0.1 deg). The pick is then validated directly on the calibrated lap model.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1g2 start %s\n', datestr(now));
txt = fileread(fullfile(root, 'tests', 'results', 'mr003_stage1g.log')); txt(txt == char(0)) = [];
blk = regexp(txt, '== free.*?direct calibrated points \[([^\]]*)\]', 'match', 'once'); if isempty(blk), error('no free block in the stage-1g log'); end
tok = regexp(blk, 'dxD ([-+\d.]+)\s+dzH ([-+\d.]+)\s+dFH ([-+\d.]+)\s+dMH ([-+\d.]+)\s+lean ([-+\d.]+) deg\s+gE ([-+\d.]+)\s+L ([-+\d.]+)\s+dd ([-+\d.]+)', 'tokens', 'once');
v = str2double(tok); names = {'dxD', 'dzH', 'dFH', 'dMH', 'lean', 'gE', 'L', 'dd'};
tp = regexp(blk, 'direct calibrated points \[([^\]]*)\]', 'tokens', 'once'); pFree = str2double(strsplit(strtrim(tp{1})));
fprintf('free run: %s | direct %s mean %.3f\n', strjoin(compose('%s %.2f', string(names'), v'), ', '), mat2str(pFree, 6), mean(pFree));
% --- same surrogate as stage 1g ---
L = load(fullfile(out, 'stage1h_surface.mat')); RS = L.RS; cfg = L.cfg; ctx = L.ctx;
ffMin = 0.36; f = RS.X(:, 1) >= ffMin; h = RS.Xh(:, 1) >= ffMin;
RS.X = RS.X(f, :); RS.Y = RS.Y(f, :); RS.Xh = RS.Xh(h, :); RS.Yh = RS.Yh(h, :); RS.lo(1) = ffMin; RS = gpSurface(RS);
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
B = frameBaseMR003REF();
hv = cell2struct(num2cell(v), names, 2); hv = rmfield(hv, 'dMH');
solve = @(ln) optimizeFrameLayout(base, RS, struct('base', B, 'configs', {cfg}, 'fixedVars', setfield(hv, 'lean', ln), 'nStarts', 2)); %#ok<SFLD>
[c0, R0] = solve(v(5)); m0 = mean(R0.pred{1, :}); tie = 3e-4 * mean(pFree);
fprintf('re-solve at the free lean %.2f: predicted mean %.3f, feasible %d (tie %.3f pts)\n', v(5), m0, R0.feasible, tie);
ok = @(R) R.feasible && mean(R.pred{1, :}) >= m0 - tie;
[cl, Rl] = solve(0); 
if ok(Rl)
    lo = 0; cB = cl; RB = Rl;
else
    lo = 0; hi = v(5); cB = c0; RB = R0;
    while hi - lo > 0.1
        mid = (lo + hi) / 2; [cm, Rm] = solve(mid);
        fprintf('  lean %.2f: predicted mean %.3f feasible %d -> %s\n', mid, mean(Rm.pred{1, :}), Rm.feasible, string(ok(Rm)));
        if ok(Rm), hi = mid; cB = cm; RB = Rm; else, lo = mid; end
    end
end
[p, ~, A] = mr003CalPoints(cB, cfg, ctx); cB.setup.arbFront_NmPerDeg = A(end, 1); cB.setup.arbRear_NmPerDeg = A(end, 2);
fprintf('\n== PICK lean %.2f ==\n', RB.S.mh.lean); fprintf('  %s\n', RB.lines{:});
fprintf('  best ARB F/R per config %s; direct calibrated points %s mean %.3f (free %.3f, tie %.3f)\n', mat2str(round(A)), mat2str(p, 6), mean(p), mean(pFree), tie);
if mean(p) < mean(pFree) - tie, warning('lower lean loses more than the tie on the direct check - keep the free lean'); 
    [cB, RB] = solve(v(5)); [p, ~, A] = mr003CalPoints(cB, cfg, ctx); cB.setup.arbFront_NmPerDeg = A(end, 1); cB.setup.arbRear_NmPerDeg = A(end, 2); end
disp(RB.rules(:, [1 2 3 4 6])); disp(RB.moves);
if isfile(fullfile(out, 'MR003_layout.mat')), copyfile(fullfile(out, 'MR003_layout.mat'), fullfile(out, 'MR003_layout_qss.mat')); end
car = cB; S = RB.S; R = RB; %#ok<NASGU>
save(fullfile(out, 'MR003_layout.mat'), 'car', 'S', 'B', 'R', 'p');
save(fullfile(out, 'stage1g2.mat'), 'v', 'pFree', 'p', 'A', 'RB');
run(fullfile(root, 'tests', 'dev', 'dev_mr003_stations.m'));
fprintf('STAGE1G2 DONE %s\n', datestr(now));
