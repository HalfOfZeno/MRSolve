function tests = test_viz_mr004
%TEST_VIZ_MR004 The MR004 frame / packaging / scoring / unsprung dashboards (viz/app, 4 Nov 2026) draw without
% error on hidden figures: on the MR003 layout (reports/MR003/MR003_layout.mat: frame stations, car, mass table,
% stage1j Tmin) where it exists, on synthetic data for the models not built yet (opt/optimizeFrameMembers, the
% unsprung-mass model, the 7-DOF + unsprung transient model), and each degrades to a note on missing inputs.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
f = fullfile(root, 'tests', 'fixtures', 'MR003_layout.mat');
testCase.TestData.root = root; testCase.TestData.hasLayout = isfile(f);
if testCase.TestData.hasLayout
    L = load(f, 'S', 'car'); testCase.TestData.S = L.S; testCase.TestData.car = L.car;
end
end

function fig = hiddenFigure(testCase)
fig = figure('Visible', 'off');
testCase.addTeardown(@() close(fig));
end

function S = layout(testCase)
assumeTrue(testCase, testCase.TestData.hasLayout, 'tests/fixtures/MR003_layout.mat not found');
S = testCase.TestData.S;
end

% ---- 1. frame members -----------------------------------------------------------------------------------------
function testFrameMembersAllModes(testCase)
S = layout(testCase); R = frameAdapter(frameTorsionFE(S));
ax = axes(hiddenFigure(testCase)); nE = size(R.E, 1);
for m = {'sku', 'ruleClass', 'stress', 'energy'}
    H = vizFrameMembers(ax, R, m{1});
    verifyNotEmpty(testCase, H.lines, m{1}); verifyTrue(testCase, all(isgraphics(H.lines)), m{1});
    verifyEqual(testCase, numel(H.group), nE, m{1});
    nDrawn = sum(arrayfun(@(h) size(h.Faces, 1), H.lines)); verifyEqual(testCase, nDrawn, nE, [m{1} ': every member drawn once']);
    dashed = strcmp({H.lines(H.group).LineStyle}, '--')';
    verifyEqual(testCase, dashed, R.members.removed, [m{1} ': removed members (and only those) dashed']);
    if any(strcmp(m{1}, {'sku', 'ruleClass'})), verifyTrue(testCase, isgraphics(H.legend), m{1});
    else, verifyTrue(testCase, isgraphics(H.colorbar), m{1}); verifyTrue(testCase, any(isfinite(H.value)), m{1}); end
    verifyEmpty(testCase, H.note, m{1});
end
% line width grows with OD (Size A here is 25 x 2.5, smaller OD than the 25.4 B / C tubes); removed members are thin
keep = ~R.members.removed; lw = H.width; od = R.members.od_mm;
verifyGreaterThanOrEqual(testCase, min(lw(keep & od == max(od))), max(lw(keep & od == min(od))));
verifyLessThan(testCase, max(lw(~keep)), min(lw(keep)));
% rows matched by label when the table is in another order (frameTorsionFE sorts T.members by energy share)
R2 = R; R2.members = R.members(end:-1:1, :);
H2 = vizFrameMembers(ax, R2, 'energy');
verifyEqual(testCase, H2.value, 100 * R.members.energyShare, 'AbsTol', 1e-12);
% degrade: no member table / no geometry
H3 = vizFrameMembers(ax, rmfield(R, 'members'), 'stress');
verifyEqual(testCase, numel(H3.group), nE); verifyTrue(testCase, all(isgraphics(H3.lines))); verifyNotEmpty(testCase, H3.note);
H4 = vizFrameMembers(ax, struct(), 'sku');
verifyEmpty(testCase, H4.lines); verifyNotEmpty(testCase, H4.note);
end

% ---- 2. SKU order ---------------------------------------------------------------------------------------------
function testFrameSkus(testCase)
S = layout(testCase); R = frameAdapter(frameTorsionFE(S));
base = R; base.members.removed(:) = false; base.skus = skuSummary(base.members);
Q = struct('skus', skuSummary(R.members), 'members', R.members, 'baseline', base);
ax = axes(hiddenFigure(testCase));
H = vizFrameSkus(ax, Q);
verifyTrue(testCase, isgraphics(H.bar)); verifyTrue(testCase, isgraphics(H.ghost));
[tf, j] = ismember(H.sku, Q.skus.sku); verifyTrue(testCase, all(tf));
verifyEqual(testCase, H.stock(:), ceil(1.10 * Q.skus.totalLength_m(j) / 6));
verifyEqual(testCase, H.mass_kg, sum(R.members.mass_kg(~R.members.removed)), 'RelTol', 1e-12);
verifyLessThan(testCase, H.mass_kg, H.baseMass_kg);
verifyTrue(testCase, contains(ax.Title.String, 'baseline'));
% without members the mass comes from the SKU table (steel tube) and matches the member masses
H2 = vizFrameSkus(ax, struct('skus', Q.skus));
verifyEqual(testCase, H2.mass_kg, H.mass_kg, 'RelTol', 1e-9); verifyTrue(testCase, isnan(H2.baseMass_kg));
H3 = vizFrameSkus(ax, struct());
verifyNotEmpty(testCase, H3.note); verifyEmpty(testCase, H3.bar);
end

% ---- 3. packaging -----------------------------------------------------------------------------------------------
function testPackaging(testCase)
S = layout(testCase); car = testCase.TestData.car;
mt = readtable(fullfile(testCase.TestData.root, 'tests', 'fixtures', 'MR003_mass_table.csv'));
try
    P = packagingEnvelopes(S, car, struct('massTable', mt));
catch
    P = handEnvelopes();                                          % packagingEnvelopes failing must not hide a viz error
end
ax = axes(hiddenFigure(testCase));
H = vizPackaging(ax, S, P);
nPlaced = nnz(all(isfinite(P.lo), 2)); noSpace = cellstr(string(P.name(~all(isfinite(P.lo), 2))))';
verifyTrue(testCase, isgraphics(H.frame)); verifyTrue(testCase, isgraphics(H.engine)); verifyTrue(testCase, isgraphics(H.diff));
verifyEqual(testCase, numel(H.pedal), 2);                         % S.pedalEnvMC + S.pedalEnvPedal
verifyEqual(testCase, numel(H.env), nPlaced);
verifyEqual(testCase, sort(H.noSpace(:)), sort(noSpace(:)));
if ~isempty(noSpace), verifyTrue(testCase, contains(ax.Title.String, 'no free space')); end
% a hand-made table with one row without space, and no table at all
H2 = vizPackaging(ax, S, handEnvelopes());
verifyEqual(testCase, numel(H2.env), 1); verifyEqual(testCase, H2.noSpace, {'fuel cell'});
H3 = vizPackaging(ax, S);
verifyEmpty(testCase, H3.env); verifyEqual(testCase, numel(H3.pedal), 2);
H4 = vizPackaging(ax, struct());
verifyNotEmpty(testCase, H4.note);
end

% ---- 4. rule margins ---------------------------------------------------------------------------------------------
function testRuleMargins(testCase)
S = layout(testCase); R = checkFrameRules(S); T = R.table;
ax = axes(hiddenFigure(testCase));
H = vizRuleMargins(ax, T);
use = ~strcmp(T.kind, 'info') & ~strcmp(T.sense, 'info') & isfinite(T.value);
verifyEqual(testCase, numel(H.bars), nnz(use));
verifyEqual(testCase, height(H.rows), nnz(use));
verifyEqual(testCase, numel(H.margins), nnz(use & T.margin > 0));
verifyEqual(testCase, H.rows.pass, T.pass(H.rows.row));
% the struct is accepted too
verifyEqual(testCase, height(vizRuleMargins(ax, R).rows), nnz(use));
% synthetic: a failing row, an 'in' range, a NaN limit, a numeric '<' row, an info row
Ts = table({'X.1'; 'X.2'; 'X.3'; 'X.4'; 'X.5'}, {'fails'; 'band'; 'nan limit'; 'strict'; 'info'}, [10; 6; 3; 8; 1], ...
    {'25'; '[-20 10]'; 'NaN'; '10'; '5'}, {'>='; 'in'; '>='; '<'; 'info'}, [false; true; true; true; true], ...
    {'gate'; 'gate'; 'pack'; 'gate'; 'info'}, repmat({''}, 5, 1), [2; 0.75; 0; 0.5; 0], ...
    'VariableNames', {'rule', 'check', 'value', 'limit', 'sense', 'pass', 'kind', 'note', 'margin'});
Hs = vizRuleMargins(ax, Ts);
verifyEqual(testCase, Hs.rows.row', [1 4 2]);                      % fail first, then least slack beyond the margin; NaN limit and info dropped
verifyEqual(testCase, Hs.rows.slack', [-15 2 4], 'AbsTol', 1e-12); % 10 - 25; 10 - 8; min(6 + 20, 10 - 6)
c = vizColors();
verifyEqual(testCase, Hs.bars(1).FaceColor, c.warn); verifyEqual(testCase, Hs.bars(2).FaceColor, c.ok);
Hn = vizRuleMargins(ax, table());
verifyNotEmpty(testCase, Hn.note); verifyEmpty(testCase, Hn.bars);
end

% ---- 5. weld flags ------------------------------------------------------------------------------------------------
function testWeldFlags(testCase)
S = layout(testCase); W = weldabilityCheck(S);
% + a hoop bend row ('FH', placed at the hoop top) and an unknown node (reported, not an error)
W2 = [W; {'FH', 'bend radius < 3 x OD', 60, 76.2, 'F.5.2.1'}; {'ZZ9', 'made-up issue', 1, 2, ''}];
ax = axes(hiddenFigure(testCase));
H = vizWeldFlags(ax, S, W2);
verifyTrue(testCase, isgraphics(H.frame));
verifyEqual(testCase, H.unmapped, {'ZZ9'});                         % every weldabilityCheck node name maps to a frame node
verifyEqual(testCase, height(H.nodes), numel(unique(string(W.node))) + 1);
verifyTrue(testCase, any(H.nodes.node == "FH"));
verifyNotEmpty(testCase, H.markers); verifyTrue(testCase, all(isgraphics(H.markers)));
verifyNotEmpty(testCase, H.labels); verifyTrue(testCase, all(isgraphics(H.labels)));
verifyTrue(testCase, all(H.nodes.severity >= 0.1 & H.nodes.severity <= 1));
verifyTrue(testCase, contains(H.note, 'ZZ9'));
% node coordinates match the FE model's
T = frameTorsionFE(S); i = find(H.nodes.node == "F1", 1); verifyNotEmpty(testCase, i);
ab = regexp(T.lab, '-', 'split'); e = find(cellfun(@(q) strcmp(q{1}, 'F1'), ab), 1);
verifyEqual(testCase, H.nodes.xyz(i, :), T.X(T.E(e, 1), :), 'AbsTol', 1e-9);
% no flags: the frame is still drawn, with a note
H3 = vizWeldFlags(ax, S, W([], :));
verifyTrue(testCase, isgraphics(H3.frame)); verifyEmpty(testCase, H3.markers); verifyNotEmpty(testCase, H3.note);
end

% ---- 6. FS points -----------------------------------------------------------------------------------------------
function testFsPoints(testCase)
f = fullfile(testCase.TestData.root, 'reports', 'MR003', 'stage1j.mat');
if isfile(f), J = load(f, 'Tmin'); Tmin = J.Tmin; else, Tmin = [3.369 4.678 61.31 64.55]; end
T = Tmin .* [1.10 1.05 1.20 0.98];                                 % endurance faster than Tmin -> uncapped > 250
[P, per] = fsScore2027(T, Tmin);
[ep, EF] = fsEfficiency2027(1400, 3.2, 1400^2 * 3.0);
eff = struct('points', ep, 'EF', EF, 'EFmin', 1400^2 * 3.0);
ax = axes(hiddenFigure(testCase));
H = vizFsPoints(ax, per, eff);
verifyEqual(testCase, numel(H.bars), 3); verifyTrue(testCase, all(isgraphics(H.bars))); verifyTrue(testCase, isgraphics(H.ghost));
verifyEqual(testCase, H.points(1:3), per(1:3), 'AbsTol', 1e-12);
verifyEqual(testCase, H.points(4), 250);                            % capped (A 1.2.8)
verifyGreaterThan(testCase, P, H.total - ep);                       % the uncapped sum is larger
verifyEqual(testCase, H.total, sum(min(per, [50 50 100 250])) + ep, 'AbsTol', 1e-9);
verifyEqual(testCase, H.max, 525);
% several samples -> whiskers; no efficiency -> 'not scored'
[~, per2] = fsScore2027(T .* [1; 1.02; 1.05], Tmin);
H2 = vizFsPoints(ax, per2, []);
verifyTrue(testCase, isgraphics(H2.whisker)); verifyTrue(testCase, isnan(H2.points(5))); verifyEqual(testCase, H2.max, 450);
H3 = vizFsPoints(ax, []);
verifyNotEmpty(testCase, H3.note);
end

% ---- 7. unsprung --------------------------------------------------------------------------------------------------
function testUnsprung(testCase)
U = syntheticUnsprung();
ax = axes(hiddenFigure(testCase));
H = vizUnsprung(ax, U);
verifyEqual(testCase, numel(H.bars), 7); verifyTrue(testCase, all(isgraphics(H.bars)));
verifyEqual(testCase, size(H.mass), [4 7]);
verifyEqual(testCase, H.corner_kg, [10.35 10.35 10.05 10.05], 'AbsTol', 1e-9);  % front corners carry the steering-arm share
verifyEqual(testCase, H.total_kg, U.total_kg, 'AbsTol', 1e-9);
verifyNumElements(testCase, H.labels, 4);
verifyEmpty(testCase, H.note);
H2 = vizUnsprung(ax, struct());
verifyNotEmpty(testCase, H2.note);
end

% ---- 8. wheel hop -------------------------------------------------------------------------------------------------
function testWheelHop(testCase)
[res, resRigid] = syntheticTransient();
ax = axes(hiddenFigure(testCase));
H = vizWheelHop(ax, res);
verifyFalse(testCase, H.rigid);
verifyEqual(testCase, numel(H.fz), 4); verifyEqual(testCase, numel(H.zu), 4);
verifyTrue(testCase, all(isgraphics([H.fz H.zu])));
verifyTrue(testCase, isgraphics(H.lift));                           % the RL trace dips below zero
verifyGreaterThan(testCase, H.unloadedPct(3), 0); verifyEqual(testCase, H.unloadedPct([1 2 4]), [0 0 0]);
verifyEqual(testCase, H.zuRange_mm, 2 * 1000 * [0.004 0.004 0.008 0.004], 'RelTol', 0.02);
% rigid model: Fz only, with the note; the 4 x n Fz layout of maneuverSim is accepted too; axes reused after yyaxis
H2 = vizWheelHop(ax, resRigid);
verifyTrue(testCase, H2.rigid); verifyEmpty(testCase, H2.zu); verifyEqual(testCase, numel(H2.fz), 4);
verifyTrue(testCase, contains(H2.note, 'rigid unsprung model'));
H3 = vizWheelHop(ax, struct());
verifyNotEmpty(testCase, H3.note);
end

% ==== fixtures / adapters ============================================================================================
function R = frameAdapter(T)
% stand-in for opt/optimizeFrameMembers (not built yet): the R contract from the beam-FE model, one member row per
% T.E row (T.lab order). Profiles = frameTorsionFE's prof table; synthetic utilisation from the energy share.
prof = struct('A', [25 2.5], 'B', [25.4 1.6], 'C', [25.4 1.24], 'D', [25.4 1.24], 'E', [60 5]);
cls = struct('A', 'A', 'B', 'B', 'C', 'C', 'D', 'D', 'E', 'NS');
[~, loc] = ismember(T.lab, T.members.member); M = T.members(loc, :);
sz = M{:, 'size'}; n = height(M);
od = cellfun(@(s) prof.(s)(1), sz); wall = cellfun(@(s) prof.(s)(2), sz);
ruleClass = cellfun(@(s) cls.(s), sz, 'UniformOutput', false);
sku = compose("%.3fx%.3f", od / 25.4, wall / 25.4);
mass_kg = 7.85e-6 * pi / 4 * (od.^2 - (od - 2 * wall).^2) .* M.length_mm;
stressRatio = 1.1 * M.energyShare / max(M.energyShare);            % the top tube fails (> 1) on purpose
bucklingRatio = 0.9 * stressRatio .* M.length_mm / max(M.length_mm);
[~, o] = sort(M.energyShare); removed = false(n, 1); removed(o(1:4)) = true;
members = table(M.member, ruleClass, od, wall, sku, M.length_mm, mass_kg, stressRatio, bucklingRatio, M.energyShare, removed, ...
    'VariableNames', {'member', 'ruleClass', 'od_mm', 'wall_mm', 'sku', 'length_mm', 'mass_kg', 'stressRatio', 'bucklingRatio', 'energyShare', 'removed'});
R = struct('X', T.X, 'E', T.E, 'lab', {T.lab}, 'members', members);
end

function K = skuSummary(M)
% the R.skus table (sku, od_mm, wall_mm, count, totalLength_m) of the members not removed
M = M(~M.removed, :);
[g, sku] = findgroups(M.sku);
K = table(sku, splitapply(@(x) x(1), M.od_mm, g), splitapply(@(x) x(1), M.wall_mm, g), splitapply(@numel, M.od_mm, g), ...
    splitapply(@sum, M.length_mm, g) / 1000, 'VariableNames', {'sku', 'od_mm', 'wall_mm', 'count', 'totalLength_m'});
end

function P = handEnvelopes()
% packagingEnvelopes-shaped table: one placed box, one without free space
P = table({'fuel cell'; 'radiator'}, [290 240 190; 320 150 340], [NaN NaN NaN; 945 400 285], [NaN NaN NaN; 785 325 115], ...
    [NaN NaN NaN; 1105 475 455], [1292 0 151; 1391 250 203], [NaN; 478], {'behindFirewall'; 'sidePod'}, {''; ''}, ...
    'VariableNames', {'name', 'size_mm', 'centre', 'lo', 'hi', 'comMassTable', 'shift_mm', 'region', 'note'});
end

function U = syntheticUnsprung()
% team-scale numbers from the brief: wheel + tyre 6.5, upright 0.9, hub 0.6, rotor 0.5, caliper 0.45, bearings 0.3,
% half links 0.8 kg; the front corners add a 0.3 kg steering-arm share
nm = {'wheel + tyre'; 'upright'; 'hub'; 'rotor'; 'caliper'; 'bearings'; 'half links'};
m = [6.5; 0.9; 0.6; 0.5; 0.45; 0.3; 0.8]; r = [200; 60; 40; 85; 80; 35; 100];
src = {'REAL'; 'PLACEHOLDER'; 'PLACEHOLDER'; 'REAL'; 'REAL'; 'REAL'; 'PLACEHOLDER'};
cn = {'FL', 'FR', 'RL', 'RR'};
for k = 1:4
    T = table(nm, m, r, src, 'VariableNames', {'name', 'mass_kg', 'r_mm', 'source'});
    if k <= 2, T.mass_kg(strcmp(T.name, 'half links')) = 0.8 + 0.3; end
    U.corner(k) = struct('name', cn{k}, 'components', T, 'mass_kg', sum(T.mass_kg), ...
        'wheelInertia_kgm2', sum(T.mass_kg .* (T.r_mm / 1000).^2), 'cgHeight_m', 0.229);
end
U.total_kg = sum([U.corner.mass_kg]);
end

function [res, resRigid] = syntheticTransient()
% 7-DOF + unsprung transient result: states = transientStateNames() + zu_* + zudot_*, Fz n x 4 (res.out.Fz)
t = (0:0.001:2)'; n = numel(t);
nm = [transientStateNames(), {'zu_FL', 'zu_FR', 'zu_RL', 'zu_RR', 'zudot_FL', 'zudot_FR', 'zudot_RL', 'zudot_RR'}];
x = zeros(n, numel(nm)); A = [0.004 0.004 0.008 0.004]; f = 14;   % wheel-hop ~14 Hz
cn = {'FL', 'FR', 'RL', 'RR'};
for k = 1:4
    x(:, strcmp(nm, ['zu_' cn{k}])) = A(k) * sin(2 * pi * f * t + k);
    x(:, strcmp(nm, ['zudot_' cn{k}])) = A(k) * 2 * pi * f * cos(2 * pi * f * t + k);
end
Fz = 800 + [400 400 900 400] .* sin(2 * pi * f * t + (1:4));       % RL dips to -100 N
res = struct('t', t, 'x', x, 'stateNames', {nm}, 'out', struct('Fz', Fz));
resRigid = struct('t', t, 'x', zeros(n, numel(transientStateNames())), 'Fz', Fz');   % maneuverSim layout: 4 x n
end
