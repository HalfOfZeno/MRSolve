function tests = test_page_corners
%TEST_PAGE_CORNERS Corners & kinematics page (M3, 20 Nov 2026), headless: the corner record import (stageCornersPack),
% its view and the page, on a small fixture (appPagesFixture: invented numbers) and, when the F04G + R05B shadow record
% is on this machine, on the real record. Run B beside run A; a run without the stage shows a note, never an error.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.TestData.work = tempname; mkdir(tc.TestData.work);
tc.TestData.out = appPagesFixture('cornersPack', tc.TestData.work);
end

function teardownOnce(tc)
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testViewIsSmallAndComplete(tc)
out = tc.TestData.out; V = viewCornersPack(out);
[fn, schema] = stageViews('cornersPack');
tc.verifyEqual(func2str(fn), 'viewCornersPack'); tc.verifyEqual(V.schema, schema);
tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
tc.verifyEqual(numel(V.points.name), 10, 'hardpoints only: the frame NODE rows are not hardpoints');
tc.verifyEqual(V.points.axle{strcmp(V.points.name, 'RLBJO_L')}, 'rear'); tc.verifyEqual(V.points.axle{strcmp(V.points.name, 'FWC_L')}, 'front');
tc.verifyEqual(size(V.links.A), [4 3]); tc.verifyEqual(size(V.frame.A, 1), 4, 'three members and one hoop segment');
tc.verifyEqual(V.num.motionRatio, [0.90 0.97]);
k = find(strcmp({V.act.item}, 'motionRatio'), 1); tc.verifyEqual({V.act(k).front, V.act(k).rear}, {'0.9', '0.97'});
tc.verifyFalse(any(strcmp({V.act.item}, 'hostPivot')), 'nested records are not table rows');
k = find(strcmp({V.clear.item}, 'pivotToHost'), 1); tc.verifyEqual(V.clear(k).frontOld, '17.4');
k = find(strcmp({V.kin.item}, 'apex'), 1); tc.verifyEqual(V.kin(k).front, '[56.8 55]');
tc.verifyTrue(any(startsWith({V.summary.quantity}, 'front F0X: corner run')));
end

function testPageDraws(tc)
V = viewCornersPack(tc.TestData.out);
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageCorners(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, 'corners F0X + R0X'); tc.verifySubstring(P.ui.note.Text, '0.900 front / 0.970 rear');
tc.verifyEqual(height(P.ui.points.Data), 10); tc.verifyEqual(width(P.ui.points.Data), 6, 'no run B: no B columns');
tc.verifyEqual(height(P.ui.kin.Data), 3); tc.verifyEqual(height(P.ui.moved.Data), 1); tc.verifyEqual(height(P.ui.recheck.Data), 2);
tc.verifyNotEmpty(P.ui.ax3.Children); tc.verifyNotEmpty(P.ui.axShaft.Children); tc.verifyNotEmpty(P.ui.axAct.Children);
for key = P.ui.axle.ItemsData
    P.ui.axle.Value = key{1}; P.ui.axle.ValueChangedFcn([], []);
    tc.verifyNotEmpty(P.ui.ax3.Children, sprintf('axle view %s draws', key{1}));
end
tc.verifyEqual(P.ui.docTable.Data, {'a', '1', '2'});
end

function testRunBBesideRunA(tc)
VA = viewCornersPack(tc.TestData.out);
ob = tc.TestData.out; ob.label = 'F0W + R0W'; ob.axle(1).actuation.motionRatio = 0.91;
k = find(strcmp({ob.skeleton.point.name}, 'FBCP_L'), 1); ob.skeleton.point(k).xyz = ob.skeleton.point(k).xyz + [3 4 0];
VB = viewCornersPack(ob);
store = struct('view', @(id, ~) byRun(id, VA, VB));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageCorners(f); P.render(store, 'A', 'B');
tc.verifySubstring(P.ui.note.Text, 'B: F0W + R0W');
T = P.ui.points.Data; tc.verifyEqual(T.moved_A_from_B_mm(strcmp(T.point, 'FBCP_L')), 5, 'AbsTol', 1e-9);
A = P.ui.act.Data; tc.verifyEqual(A.('front, run B'){strcmp(A{:, 1}, 'motionRatio')}, '0.91');
end

function testRunWithoutTheStageShowsANote(tc)
store = struct('view', @(~, ~) deal([], 'unknown-stage'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageCorners(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, 'Stage cornersPack: unknown-stage');
tc.verifyEqual(height(P.ui.points.Data), 0);
end

function testRealCornerRecord(tc)
% F04G + R05B of 19 Nov 2026 (shadow files; skipped on a checkout that does not have them)
root = suiteRoot(); rec = fullfile(root, 'runs', '_dev', 'cadpack', 'actuation', 'hp_F04G_R05B.mat');
tc.assumeTrue(isfile(rec) && isfile(fullfile(root, 'runs', '_dev', 'cadpack', 'frame', 'MR003_frame_r6p2_skeleton.csv')), 'F04G + R05B shadow record not on this machine');
def = stageCornersPack(); rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', root);
spec = struct('kind', 'struct', 'id', 'MR003A', 'hash', 'x');
out = stageCornersPack(spec, def.inputs(spec, struct(), struct(), rc), rc);
L = load(rec, 'check');
g = def.gate(out); tc.verifyTrue(g.pass, g.message);
tc.verifyEqual(out.label, 'F04G + R05B');
tc.verifyEqual(out.axle(1).actuation.motionRatio, L.check.frontMetrics.motionRatio); tc.verifyEqual(out.axle(2).clear.nRows, L.check.rear.nRows);
tc.verifyTrue(all([out.crossCheck.ok]), 'the moved actuation points are the skeleton''s points');
V = viewCornersPack(out);
tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageCorners(f); P.render(store, 'A', '');
tc.verifyEqual(height(P.ui.points.Data), numel(V.points.name)); tc.verifyGreaterThan(height(P.ui.clear.Data), 10);
end

function [V, st] = byRun(id, VA, VB)
st = 'ok'; if strcmp(id, 'B'), V = VB; else, V = VA; end
end
