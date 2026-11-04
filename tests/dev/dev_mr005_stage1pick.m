% dev_mr005_stage1pick (4 Nov 2026): MR005 STEP 1 pick - the wheelbase-seed runs (dev_mr005_stage1.m, stage1_L*.mat) ranked
% on the DIRECT lap sim (the surrogate only proposes), then the pedal tray of MR004 pass 2 (dev_mr004_tray_layout: the
% pedal box on two floor laterals at the FLFAI / FUFAI post feet - the frame FE showed the front bay needs them) applied
% to the picked stations. Writes reports/MR005/MR005_layout.mat (car, S, B, R, p - the MR003_layout format).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o4 = fullfile(root, 'reports', 'MR004');
F = dir(fullfile(out, 'stage1_L*.mat')); rows = cell(0, 7); Ds = {};
for k = 1:numel(F)
    D = load(fullfile(out, F(k).name)); Ds{end + 1} = D; %#ok<SAGROW>
    rows(end + 1, :) = {F(k).name, D.L0, D.RB.S.L, D.RB.feasible, D.RB.pred{1, 1}, mean(D.P3), mat2str(D.T3, 5)}; %#ok<SAGROW>
end
% stage1_Lref.mat = MR003 v3's own stations (dev_mr005_stage1ref): a surrogate proposal must beat it on the direct sim
T = cell2table(rows, 'VariableNames', {'file', 'seedL', 'L', 'feasible', 'surrogate', 'direct', 'times'}); disp(T);
ok = find([T.feasible]); if isempty(ok), error('no feasible stage-1 run'); end
[~, j] = max(T.direct(ok)); j = ok(j); D = Ds{j};
fprintf('PICK %s: L %.1f, direct %.2f FS points\n', T.file{j}, T.L(j), D.P3); if isfield(D.RB, 'lines'), fprintf('  %s\n', D.RB.lines{:}); end
car = D.cB; S = D.RB.S; B = D.B; R = D.RB; p = D.P3;
% ---- FS T 3.20.1 pedal clearance (MR005): behind the bulkhead REAR plane (the AIP + 25 mm lies ahead of it with a 25.4 tube),
% 0 mm + 3 mm build tolerance instead of the FSAE F.8.6.3 25 mm the searches / MR003 stations used: the bulkhead moves
% rearward by up to 25 mm where the pedal box sets it (shorter front bay, lighter nose)
x0b = S.bh.x; B.pedalBox.clearance = 3; S2 = frameStations(B, R.v);
fn2 = setdiff(fieldnames(S), fieldnames(S2)); for k2 = 1:numel(fn2), S2.(fn2{k2}) = S.(fn2{k2}); end
R2 = checkFrameRules(S2);
if R2.nFailed == 0, S = S2; fprintf('FS T 3.20.1 pedal clearance: bulkhead X %.1f -> %.1f\n', x0b, S.bh.x);
else, fprintf('FS T 3.20.1 pedal clearance: re-derived stations fail %d rows - kept the 25 mm clearance\n', R2.nFailed); disp(R2.table(R2.g(:) > 1e-3, :)); B.pedalBox.clearance = 28; end
% ---- pedal tray (MR004 pass 2 method, dev_mr004_tray_layout.m) ----
F4 = load(fullfile(o4, 'solve_front_car_trayC.mat'));                     % MR004's clearance-checked front: its post X
xPosts = [F4.hp.lower.legPoints(1, 1), F4.hp.upper.legPoints(1, 1)];      % front axle = origin, so they carry over
zRail = @(x) S.bh.z0 + (S.fh.baseZ - S.bh.z0) * (x - S.bh.x) / (S.fh.x - S.bh.x);
zTray = max(zRail(xPosts)) + S.tubeR + 3;                                 % lateral top + 3 mm tray plate
dz = max(zTray - S.pedalEnv(3, 1), 0);
xCrit = S.bh.x + (zTray - S.tubeR - 3 - S.bh.z0) * (S.fh.x - S.bh.x) / (S.fh.baseZ - S.bh.z0);
ov = 5; pbH = 230; mcH = 112;                                             % supplier drawing (carMR003 brakes.pedalBox_mm)
S.pedalEnv(3, :) = [zTray, zTray + pbH + ov];
if isfield(S, 'pedalEnvPedal'), S.pedalEnvPedal(3, :) = [zTray, zTray + pbH + ov]; end
if isfield(S, 'pedalEnvMC'), S.pedalEnvMC(3, :) = [zTray, zTray + mcH + ov]; end
S.pedalTray = struct('dz', dz, 'zTray', zTray, 'xMin', xCrit, 'note', 'pedal box on floor laterals at the FLFAI / FUFAI post feet');
fprintf('pedal tray: posts X %s, tray Z %.1f (+%.1f), posts held at X >= %.1f\n', mat2str(xPosts, 4), zTray, dz, xCrit);
Rr = checkFrameRules(S); bad = Rr.table(Rr.g(:) > 1e-3, :);
fprintf('rules on the tray layout: %d rows fail\n', height(bad)); if height(bad), disp(bad); end
save(fullfile(out, 'MR005_layout.mat'), 'car', 'S', 'B', 'R', 'p');
c5 = carMR005(struct('geometry', false, 'frame', false)); P = massProperties(c5);
fprintf('carMR005 (seed geometry): %.1f kg, front %.1f %%, CG %.0f mm, L %.0f, FH X %.1f, MH X %.1f lean %.2f, post X %.1f, bulkhead X %.1f\n', ...
    P.total_kg, 100 * P.frontFraction, 1000 * P.cgHeight_m, 1000 * c5.geometry.wheelbase_m, S.fh.x, S.mh.x, S.mh.lean, S.post.x, S.bh.x);
fprintf('STAGE1PICK DONE %s\n', datestr(now));
