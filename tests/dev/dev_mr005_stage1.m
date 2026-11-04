% dev_mr005_stage1 (4 Nov 2026): MR005 STEP 1 - frame stations + free components on the MR005 surface
% (reports/MR005/stage1i_surface.mat), FS 2027 D 9.1.1 points, full aero, the team pedal box in the stations from the start
% (MR003 applied it after the search), lean 8 deg (team decision, MR003 stage 1l: inside the 0.03 % tie of the free lean)
% and the WHEELBASE FREE (FS 2027 T 2.9.1 >= 1525 mm; the surface box ends at 1700). Patternsearch is local, so the
% wheelbase is searched from several seeds in parallel processes:
%   env MR005_L0 = seed wheelbase (mm), MR005_TAG.  Writes reports/MR005/stage1_<tag>.mat (+ the direct lap-sim check).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); out = fullfile(root, 'reports', 'MR005');
L0 = str2double(getenv('MR005_L0')); tag = getenv('MR005_TAG'); if isempty(tag), tag = sprintf('L%d', round(L0)); end
fprintf('MR005 stage 1 (%s, seed L %.0f) start %s\n', tag, L0, datestr(now));
L = load(fullfile(out, 'stage1i_surface.mat')); RS = L.RS; G = L.G; ctx = L.ctx; Vc = L.Vc;
J = load(fullfile(o3, 'stage1j.mat'), 'pick', 'Tmin', 'PE'); Tmin = J.Tmin;
base = mr005Base();
B = mr005FrameBase();
sur = struct('lo', RS.lo, 'hi', RS.hi, 'names', {RS.names}, 'predict', @(x) fsScore2027(sel4(G.predict(x)), Tmin));
x0 = J.pick; x0.L = L0; fx = struct('lean', 8);
t1 = tic;
[cB, RB] = optimizeFrameLayout(base, sur, struct('base', B, 'configs', {{'full'}}, 'fixedVars', fx, 'x0', x0, 'nStarts', 1, 'maxEvals', 3000, 'rules', struct('fast', true)));
fprintf('\n== %s (%.0f s) ==\n', tag, toc(t1)); fprintf('  %s\n', RB.lines{:});
t1 = tic; [P3, T3, A3, per3] = mr003FsDirect(cB, 'full', ctx, Vc, Tmin); cB.setup.arbFront_NmPerDeg = A3(1); cB.setup.arbRear_NmPerDeg = A3(2);
fprintf('DIRECT full aero %s: %.2f %s (times %s, bars %s, %.0f s)\n', tag, P3, mat2str(per3, 4), mat2str(T3, 5), mat2str(round(A3)), toc(t1));
disp(RB.rules(RB.rules.margin < 5, :));
save(fullfile(out, sprintf('stage1_%s.mat', tag)), 'cB', 'RB', 'B', 'P3', 'T3', 'A3', 'per3', 'L0');
fprintf('STAGE1 %s DONE %s\n', tag, datestr(now));
function Y = sel4(Y), Y = Y(:, 1:4); end
