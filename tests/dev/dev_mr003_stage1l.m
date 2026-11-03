% dev_mr003_stage1l (3 Nov 2026): MR003 step 1 with BUILD TOLERANCES (chassis/buildTolerance.m, ISO 13920 class B, added
% to every rule / packaging row; T.1.1 width +2 per side; USIS band -3 per side; tabs 16..23). Seeded from the v1 layout
% (lean 8 deg, user), lean and wheelbase held, the other stations + free components re-solved; direct FS check.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1l start %s\n', datestr(now));
L = load(fullfile(out, 'stage1i_surface.mat')); RS = L.RS; G = L.G; ctx = L.ctx; Vc = L.Vc;
J = load(fullfile(out, 'stage1j.mat'), 'pick', 'Tmin', 'PE'); Tmin = J.Tmin;
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
B = frameBaseMR003REF();
S0 = frameStations(B, J.pick); R0 = checkFrameRules(S0);
bad = R0.table(R0.g(:) > 1e-3, {'rule', 'check', 'value', 'limit', 'margin'});
fprintf('v1 stations with build tolerance: %d rows fail\n', height(bad)); disp(bad);
sur = struct('lo', RS.lo, 'hi', RS.hi, 'names', {RS.names}, 'predict', @(x) fsScore2027(sel4(G.predict(x)), Tmin));
fx = struct('lean', J.pick.lean, 'L', J.pick.L);
t1 = tic;
[cB, RB] = optimizeFrameLayout(base, sur, struct('base', B, 'configs', {{'full'}}, 'fixedVars', fx, 'x0', J.pick, 'nStarts', 3, 'maxEvals', 3000));
fprintf('\n== PICK (tolerance-aware, %.0f s) ==\n', toc(t1)); fprintf('  %s\n', RB.lines{:});
if ~RB.feasible, error('no layout passes every rule with the build tolerance'); end
[P3, T3, A3, per3] = mr003FsDirect(cB, 'full', ctx, Vc, Tmin); cB.setup.arbFront_NmPerDeg = A3(1); cB.setup.arbRear_NmPerDeg = A3(2);
fprintf('DIRECT full aero: MR003 %.2f %s (times %s, bars %s) vs MR002E %.2f\n', P3, mat2str(per3, 4), mat2str(T3, 5), mat2str(round(A3)), J.PE);
disp(RB.rules(:, [1 2 3 4 6])); disp(RB.moves);
copyfile(fullfile(out, 'MR003_layout.mat'), fullfile(out, 'MR003_layout_v1.mat'));
car = cB; S = RB.S; R = RB; p = P3; %#ok<NASGU>
save(fullfile(out, 'MR003_layout.mat'), 'car', 'S', 'B', 'R', 'p');
pick = RB.v; PE = J.PE; save(fullfile(out, 'stage1j.mat'), 'pick', 'RB', 'Tmin', 'PE', 'P3', 'T3', 'A3', 'Vc');
run(fullfile(root, 'tests', 'dev', 'dev_mr003_stations.m'));
fprintf('STAGE1J DONE %s\n', datestr(now));
function Y = sel4(Y), Y = Y(:, 1:4); end
