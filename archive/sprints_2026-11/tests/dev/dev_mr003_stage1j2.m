% dev_mr003_stage1j2 (3 Nov 2026): finish MR003 step 1 from the stage-1j FREE run (read from its log). The free run put the
% Main Hoop lean at 9.96 deg, against the < 10 deg limit (F.5.8.3.a / FS T 3.9.2) - no build margin. Lean only enters the
% lap model through hoop mass / CG (QSS scan: 8 vs 9 deg = 0.02 % of the points, below the surrogate error), so it is set
% by rule margin: the hoop is rotated about its TOP (helmet-line geometry and harness / head-restraint heights held) and
% the LOWEST lean that passes every gate rule is taken. Free components re-solved at those stations, then direct FS check.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 1j2 start %s\n', datestr(now));
txt = fileread(fullfile(root, 'tests', 'results', 'mr003_stage1j.log')); txt(txt == char(0)) = [];
tok = regexp(txt, '== free.*?dxD ([-+\d.]+)\s+dzH ([-+\d.]+)\s+dFH ([-+\d.]+)\s+dMH ([-+\d.]+)\s+lean ([-+\d.]+) deg\s+gE ([-+\d.]+)\s+L ([-+\d.]+)\s+dd ([-+\d.]+)', 'tokens', 'once');
names = {'dxD', 'dzH', 'dFH', 'dMH', 'lean', 'gE', 'L', 'dd'}; v0 = cell2struct(num2cell(str2double(tok)), names, 2);
L = load(fullfile(out, 'stage1i_surface.mat')); RS = L.RS; G = L.G; ctx = L.ctx; Vc = L.Vc;
base = carMR002Eref(); base.structure.compliance.model = 'rigid'; base.powertrain.engine.redline_rpm = 14400;
if isfield(base.powertrain, 'control'), base.powertrain = rmfield(base.powertrain, 'control'); end
B = frameBaseMR003REF();
[~, TE] = mr003FsDirect(base, 'full', ctx, Vc, ones(1, 4)); Twin = [3.369 4.678]; kq = mean(TE(1:2) ./ Twin); Tmin = [Twin, TE(3:4) / kq];
PE = mr003FsDirect(base, 'full', ctx, Vc, Tmin);
S0 = frameStations(B, v0); top = S0.mh.topSurf;                       % hoop top held
pick = v0;
% user 3 Nov: lean 8 deg (2 deg build margin to F.5.8.3, close to MR002E 8.5) - the lowest-legal 0.5 deg moved the base
% 205 mm rearward, dropped K 2420 -> 1760 and left the engine / heel clearances at their limits (stage1j2_lean05.log)
for ln = 8
    v = v0; v.lean = ln;
    S = frameStations(B, v); v.dMH = v.dMH + (top(1) - S.mh.topSurf(1));   % rotate about the top: shift the base so the top X stays
    S = frameStations(B, v); R = checkFrameRules(S);
    bad = R.table(R.g(:) > 1e-3, :);                                 % R.g <= 0 passes (with its design margin)
    fprintf('  lean %.1f: MH base X %.1f, top X %.1f, failing %d %s\n', ln, S.mh.x, S.mh.topSurf(1), height(bad), strjoin(bad.check', ' | '));
    if isempty(bad), pick = v; break, end
    error('lean %.1f fails a gate rule', ln);
end
fprintf('lean pick %.1f deg (free run %.2f)\n', pick.lean, v0.lean);
[cB, RB] = optimizeFrameLayout(base, struct('lo', RS.lo, 'hi', RS.hi, 'names', {RS.names}, 'predict', @(x) fsScore2027(sel4(G.predict(x)), Tmin)), ...
    struct('base', B, 'configs', {{'full'}}, 'fixedVars', pick, 'nStarts', 2));
fprintf('\n== PICK ==\n'); fprintf('  %s\n', RB.lines{:});
[P3, T3, A3, per3] = mr003FsDirect(cB, 'full', ctx, Vc, Tmin); cB.setup.arbFront_NmPerDeg = A3(1); cB.setup.arbRear_NmPerDeg = A3(2);
fprintf('DIRECT full aero: MR003 %.2f %s (times %s, bars %s) vs MR002E %.2f\n', P3, mat2str(per3, 4), mat2str(T3, 5), mat2str(round(A3)), PE);
PEn = mr003FsDirect(base, 'none', ctx, Vc, Tmin); P3n = mr003FsDirect(cB, 'none', ctx, Vc, Tmin);
fprintf('DIRECT no aero: MR003 %.2f vs MR002E %.2f\n', P3n, PEn);
disp(RB.rules(:, [1 2 3 4 6])); disp(RB.moves);
if isfile(fullfile(out, 'MR003_layout.mat')), copyfile(fullfile(out, 'MR003_layout.mat'), fullfile(out, 'MR003_layout_prev.mat')); end
car = cB; S = RB.S; R = RB; p = P3; %#ok<NASGU>
save(fullfile(out, 'MR003_layout.mat'), 'car', 'S', 'B', 'R', 'p');
save(fullfile(out, 'stage1j.mat'), 'v0', 'pick', 'RB', 'TE', 'Tmin', 'PE', 'P3', 'T3', 'A3', 'P3n', 'PEn', 'Vc');
run(fullfile(root, 'tests', 'dev', 'dev_mr003_stations.m'));
fprintf('STAGE1J DONE %s\n', datestr(now));
function Y = sel4(Y), Y = Y(:, 1:4); end
