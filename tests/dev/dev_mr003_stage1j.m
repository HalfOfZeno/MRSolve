% dev_mr003_stage1j (3 Nov 2026): MR003 STEP 1 - stations on the FS Alpe Adria objective (user, 3 Nov): FS Rules 2027
% D 9.1.1 scoring (rules/fsScore2027.m), full aero, Tmin from the FSG 2026 results (user, 3 Nov), 6-course
% ensemble, grip calibrated at the bench car's 10/50/90 % cornering speeds. Event-time GP surrogate from stage 1i.
% Then: lean decided by rule margin (lowest lean within the 0.03 % tie of the free optimum, MH base re-solved), direct
% validation, no-aero robustness check. Writes MR003_layout.mat (+ stations file).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1j start %s\n', datestr(now));
L = load(fullfile(out, 'stage1i_surface.mat')); RS = L.RS; G = L.G; ctx = L.ctx; Vc = L.Vc;
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
B = frameBaseMR003REF();
% --- benchmark: MR002E (full aero, own ARB) and Tmin from FSG26 ---
[~, TE, AE] = mr003FsDirect(base, 'full', ctx, Vc, ones(1, 4));
% Tmin from FSG 2026 results (user 3 Nov): Acceleration / Skidpad layouts are fixed by the rules (D 4, D 5), so the FSG26
% winning times transfer directly (3.369 s, 4.678 s). Autocross / Endurance courses differ year to year, so their Tmin is
% MR002E's sim time divided by the mean sim-to-winner ratio of the two fixed-layout events.
Twin = [3.369 4.678]; kq = mean(TE(1:2) ./ Twin); Tmin = [Twin, TE(3:4) / kq];
fprintf('Tmin (FSG26-based): %s; MR002E sim / FSG26 winner: accel %.3f skid %.3f -> AX/End factor %.3f\n', mat2str(Tmin, 5), TE(1) / Twin(1), TE(2) / Twin(2), kq);
[PE, ~, ~, perE] = mr003FsDirect(base, 'full', ctx, Vc, Tmin);
fprintf('MR002E full aero: times %s, ARB %s -> FS points %.2f %s \n', mat2str(TE, 5), mat2str(round(AE)), PE, mat2str(perE, 4));
% --- FS-points surrogate from the event-time GP ---
sel = @(Y) Y(:, 1:4);
S = struct('lo', RS.lo, 'hi', RS.hi, 'names', {RS.names});
S.predict = @(x) fsScore2027(sel(G.predict(x)), Tmin);
Gv = gpSurface(RS, struct('refitAll', false));          % TRUE hold-out: trained on the fit samples only (L.G is refit on all)
ph = fsScore2027(sel(Gv.predict(RS.Xh)), Tmin); yh = fsScore2027(RS.Yh(:, 1:4), Tmin); ok = isfinite(yh);
r2 = 1 - sum((ph(ok) - yh(ok)).^2) / sum((yh(ok) - mean(yh(ok))).^2);
fprintf('event-time GP hold-out R2 %s; FS points hold-out R2 %.4f rmse %.2f pts\n', mat2str(G.R2hold(1:4), 4), r2, sqrt(mean((ph(ok) - yh(ok)).^2)));
S.R2hold = r2;
if r2 < 0.9, error('FS-points surrogate hold-out R2 %.3f < 0.9: do not optimise the layout on it', r2); end
% --- free run ---
t1 = tic;
[c0, R0] = optimizeFrameLayout(base, S, struct('base', B, 'configs', {{'full'}}, 'fixedVars', struct('L', 1550), 'nStarts', 8));
fprintf('\n== free (%.0f s) ==\n', toc(t1)); fprintf('  %s\n', R0.lines{:});
v = cellfun(@(n) R0.v.(n), {'dxD', 'dzH', 'dFH', 'dMH', 'lean', 'gE', 'L', 'dd'}); m0 = R0.pred{1, 1}; tie = 3e-4 * m0;
% --- lean by rule margin: lowest lean within the tie, all other stations held, MH base X + free components re-solved ---
hv = R0.v; hv = rmfield(hv, 'dMH');
solve = @(ln) optimizeFrameLayout(base, S, struct('base', B, 'configs', {{'full'}}, 'fixedVars', setfield(hv, 'lean', ln), 'nStarts', 2)); %#ok<SFLD>
okf = @(R) R.feasible && R.pred{1, 1} >= m0 - tie;
cB = c0; RB = R0;
if v(5) > 0.1
    [cl, Rl] = solve(0);
    if okf(Rl), cB = cl; RB = Rl;
    else
        lo = 0; hi = v(5);
        while hi - lo > 0.1
            mid = (lo + hi) / 2; [cm, Rm] = solve(mid);
            fprintf('  lean %.2f: predicted %.3f feasible %d\n', mid, Rm.pred{1, 1}, Rm.feasible);
            if okf(Rm), hi = mid; cB = cm; RB = Rm; else, lo = mid; end
        end
    end
end
fprintf('\n== PICK lean %.2f (free %.2f; predicted %.3f vs %.3f, tie %.3f) ==\n', RB.S.mh.lean, v(5), RB.pred{1, 1}, m0, tie);
fprintf('  %s\n', RB.lines{:});
% --- direct validation + no-aero robustness ---
[P3, T3, A3, per3] = mr003FsDirect(cB, 'full', ctx, Vc, Tmin);
cB.setup.arbFront_NmPerDeg = A3(1); cB.setup.arbRear_NmPerDeg = A3(2);
fprintf('MR003 full aero direct: times %s ARB %s -> FS points %.2f %s (MR002E %.2f)\n', mat2str(T3, 5), mat2str(round(A3)), P3, mat2str(per3, 4), PE);
[~, TEn] = mr003FsDirect(base, 'none', ctx, Vc, ones(1, 4)); Tn = Tmin;   % same field Tmin: the no-aero car is scored against the same rivals
[PEn] = mr003FsDirect(base, 'none', ctx, Vc, Tn); [P3n, T3n] = mr003FsDirect(cB, 'none', ctx, Vc, Tn);
fprintf('no-aero robustness: MR003 %.2f vs MR002E %.2f FS points (times %s vs %s)\n', P3n, PEn, mat2str(T3n, 5), mat2str(TEn, 5));
disp(RB.rules(:, [1 2 3 4 6])); disp(RB.moves);
if isfile(fullfile(out, 'MR003_layout.mat')), copyfile(fullfile(out, 'MR003_layout.mat'), fullfile(out, 'MR003_layout_qss.mat')); end
car = cB; S = RB.S; R = RB; p = P3; %#ok<NASGU>
save(fullfile(out, 'MR003_layout.mat'), 'car', 'S', 'B', 'R', 'p');
save(fullfile(out, 'stage1j.mat'), 'R0', 'RB', 'TE', 'Tmin', 'PE', 'P3', 'T3', 'A3', 'P3n', 'PEn', 'Vc');
run(fullfile(root, 'tests', 'dev', 'dev_mr003_stations.m'));
fprintf('STAGE1J DONE %s\n', datestr(now));
