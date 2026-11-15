function tests = test_page_mass
%TEST_PAGE_MASS Mass & layout page (M5) and the sensitivities tab of the Robustness page, headless, from real stage
% outputs reshaped by their views (15 Nov 2026).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
def = stageLayoutMass(); rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', suiteRoot());
spec = struct('kind', 'name', 'id', 'MR002G', 'hash', 'x');
tc.TestData.outL = stageLayoutMass(spec, def.inputs(spec, struct(), struct(), rc), rc);
end

function testLayoutViewIsSmallAndComplete(tc)
V = viewLayoutMass(tc.TestData.outL);
[fn, schema] = stageViews('layoutMass');
tc.verifyEqual(func2str(fn), 'viewLayoutMass'); tc.verifyEqual(V.schema, schema);
tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
tc.verifyEqual(V.keyX.diff, 1712, 'AbsTol', 1e-9);
tc.verifyEqual(numel(V.rules), height(tc.TestData.outL.rules));
tc.verifyFalse(V.halfShaft.cvOk);
tc.verifyEmpty(V.optimize);
end

function testMassPageDraws(tc)
V = viewLayoutMass(tc.TestData.outL);
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageMass(f); P.render(store, 'A', 'B');
tc.verifyTrue(contains(P.ui.note.Text, 'OUTSIDE THE CV LIMIT'));
tc.verifyEqual(height(P.ui.rules.Data), numel(V.rules));
tc.verifyEqual(height(P.ui.stations.Data), 2, 'run B beside run A');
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
