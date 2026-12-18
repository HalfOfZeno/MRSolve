function tests = test_page_mass
%TEST_PAGE_MASS Mass & layout page (M5) and the sensitivities tab of the Robustness page, headless, from real stage
% outputs reshaped by their views (15 Nov 2026); the MR003A car-record import (stageImportCarMass, 20 Nov 2026) on a
% fixture written into a temporary folder (invented numbers) and, when the shadow files are on this machine, on the real
% MR003A record.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
def = stageLayoutMass(); rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', suiteRoot());
spec = struct('kind', 'name', 'id', 'MR002G', 'hash', 'x');
tc.TestData.outL = stageLayoutMass(spec, def.inputs(spec, struct(), struct(), rc), rc);
% ---- car-record fixture
w = tempname; mkdir(w); tc.TestData.work = w;
car = struct('mass', struct('components', massComponents(), 'driver_kg', 75), 'geometry', struct('wheelbase_m', 1.535), 'chassis', struct('torsionalStiffness_NmPerDeg', 700));
c2 = car; save(fullfile(w, 'car.mat'), 'c2');
lc = car; lc.mass.driver_kg = 80;
r63b = struct('tubeKg', 29.99, 'hot', 24, 'R', struct('K', 922.7), 'Rn', struct('K', 830.7), ...
    'I', struct('S', struct('bh', struct('x', -330), 'fh', struct('x', 30), 'mh', struct('x', 1180), 'post', struct('x', 1720), 'diff', struct('x', 1700), 'L', 1535)), 'car', lc); %#ok<NASGU>
save(fullfile(w, 'frame.mat'), 'r63b');
fid = fopen(fullfile(w, 'parts.csv'), 'w'); fprintf(fid, '%s\n', 'group,name,part,volume_mm3,mass_kg,mass_basis', 'wishbones,A,rod end,10,0.031,catalogue', 'wishbones,B,tube,20,0.5,volume x steel', 'uprights,C,upright,30,,PLACEHOLDER'); fclose(fid);
fid = fopen(fullfile(w, 'note.md'), 'w'); fprintf(fid, '%s\n', '# note', '| Total mass in the load cases | 320.8 kg | sum of static tyre loads / g |', '| Sprung mass | 264.2 kg | |'); fclose(fid);
tc.TestData.rcW = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', w);
tc.TestData.so = struct('frameFile', fullfile(w, 'frame.mat'), 'carFile', fullfile(w, 'car.mat'), 'verifyFile', '', 'partsFile', fullfile(w, 'parts.csv'), 'notesFile', fullfile(w, 'note.md'));
end

function teardownOnce(tc)
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testLayoutViewIsSmallAndComplete(tc)
V = viewLayoutMass(tc.TestData.outL);
[fn, schema] = stageViews('layoutMass');
tc.verifyEqual(func2str(fn), 'viewLayoutMass'); tc.verifyEqual(V.schema, schema);
tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
tc.verifyEqual(V.keyX.diff, 1712, 'AbsTol', 1e-9);
tc.verifyEqual(numel(V.rules), height(tc.TestData.outL.rules));
tc.verifyFalse(V.halfShaft.cvOk);
tc.verifyEmpty(V.optimize); tc.verifyEmpty(V.record, 'a layout run has no car record');
end

function testMassPageDraws(tc)
V = viewLayoutMass(tc.TestData.outL);
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageMass(f); P.render(store, 'A', 'B');
tc.verifyTrue(contains(P.ui.note.Text, 'OUTSIDE THE CV LIMIT'));
tc.verifyEqual(height(P.ui.rules.Data), numel(V.rules));
tc.verifyEqual(height(P.ui.stations.Data), 2, 'run B beside run A');
tc.verifyEqual(height(P.ui.rows.Data), 0, 'no car record in a layout run');
end

function testCarRecordImport(tc)
def = stageImportCarMass(); sp = struct('kind', 'struct', 'id', 'FIXA', 'hash', 'x'); rc = tc.TestData.rcW;
out = stageImportCarMass(sp, def.inputs(sp, struct(), tc.TestData.so, rc), rc);
tc.verifyEqual(out.frameRow.total_kg, 29.99 + 0.08 * 24, 'AbsTol', 1e-12, 'frame row = tubes + 0.080 kg per gusset end');
tc.verifyEqual(out.car.total_kg, 300 - 32 + 31.91, 'AbsTol', 1e-9, 'massComponents total (300 kg) with the frame row replaced');
tc.verifyEqual(sum(out.car.cornerWeights_kg), out.car.total_kg, 'AbsTol', 1e-9);
tc.verifyEqual(out.car.total_kg * out.car.frontFraction, sum(out.car.cornerWeights_kg(1:2)), 'AbsTol', 1e-9);
tc.verifyEqual(out.loadCaseCar.total_kg, 305, 'AbsTol', 1e-9);
tc.verifyEqual([out.massCheck.value_kg], [out.car.total_kg 305 320.8], 'AbsTol', 1e-9, 'every stated total, the note''s word for word');
tc.verifyTrue(out.mismatch); tc.verifyTrue(any(startsWith(out.gaps, 'MASS MISMATCH')));
tc.verifyTrue(any(contains(out.gaps, 'PLACEHOLDER')), 'placeholder rows are a gap');
tc.verifyTrue(any(contains(out.gaps, 'half shaft')), 'no corner run output: a gap, not a number');
tc.verifyEqual([out.cadParts.mass_kg], [0.531 0], 'AbsTol', 1e-12);
tc.verifyEqual(out.keyX.rearAxle, 1535); tc.verifyEmpty(out.rules);
g = def.gate(out); tc.verifyTrue(g.pass); tc.verifyNumElements(g.warnings, 1);
V = viewLayoutMass(out); tc.verifyFalse(V.halfShaft.known); tc.verifyNotEmpty(V.record);
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageMass(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, 'car record (import)'); tc.verifySubstring(P.ui.note.Text, 'MASS MISMATCH');
tc.verifySubstring(P.ui.note.Text, 'frame 31.91 kg (tubes 29.99 + gussets 1.92)');
tc.verifyEqual(height(P.ui.rows.Data), numel(massComponents())); tc.verifyEqual(height(P.ui.massCheck.Data), 3);
tc.verifyEqual(height(P.ui.cadParts.Data), 2); tc.verifyNotEmpty(P.ui.axTop.Children);
tc.verifySubstring(strjoin(P.ui.gaps.Value, ' '), 'GAPS'); tc.verifyEqual(height(P.ui.rules.Data), 0);
end

function testRealMR003ARecord(tc)
root = suiteRoot(); def = stageImportCarMass(); rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', root);
sp = struct('kind', 'struct', 'id', 'MR003A', 'hash', 'x');
try, in = def.inputs(sp, struct(), struct(), rc); catch e, tc.assumeFail(['MR003A sources not on this machine: ' e.message]); end
out = stageImportCarMass(sp, in, rc);
tc.verifyEqual(out.frameRow.total_kg, 31.912, 'AbsTol', 6e-4, 'the coordinator''s r6.3b frame row');
tc.verifyEqual(out.frameRow.K_NmPerDeg, 922.7, 'AbsTol', 0.06);
tc.verifyEqual(sum(out.car.cornerWeights_kg), out.car.total_kg, 'AbsTol', 1e-9);
V = viewLayoutMass(out); store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageMass(f); P.render(store, 'A', ''); tc.verifySubstring(P.ui.note.Text, 'MR003A | car record (import)');
end

function testSensitivitiesViewAndTab(tc)
rows = struct('name', {'frame mass', 'tyre grip'}, 'id', {'frameMass', 'muY'}, 'step', {2, 0.02}, 'unit', {'kg', 'x muY'}, ...
    'dU', {-1.6, 700}, 'dC', {-1.2, 480}, 'dEv', {[0 0 0 -1], [0 1 1 2]}, 'Pm', {1, 1}, 'Pp', {1, 1}, ...
    'direction', {'less', 'more'}, 'error', {'', ''});
out = struct('specId', 'T', 'specHash', 'h', 'ctx', struct('name', 'c', 'hash', 'k'), 'fidelity', 'qss', 'bars', 'frozen', ...
    'barsAt', [700 125], 'baseline', struct('uncapped', 1), 'rows', rows, 'notes', {{'n'}});
[fn, schema] = stageViews('sensitivities'); VS = fn(out);
tc.verifyEqual(VS.schema, schema);
tc.verifyEqual(VS.order, [2 1], 'tornado order: |points per step|');
tc.verifyEqual([VS.rows.perStepU], [-3.2 14], 'AbsTol', 1e-12);
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageRobustness(f);
store = struct('view', @(~, st) viewOr(st, VS));
P.render(store, 'A', '');
tc.verifyNumElements(P.ui.axSens.Children, 2, 'bars + zero line');
end

function [V, st] = viewOr(stage, VS)
if strcmp(stage, 'sensitivities'), V = VS; st = 'ok'; else, V = []; st = 'missing'; end
end
