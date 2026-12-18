function tests = test_page_structure
%TEST_PAGE_STRUCTURE Structure page (M5, 20 Nov 2026), headless: the frame record import (stageFrameStructure), its
% view and the page, on a small fixture (appPagesFixture: invented numbers) and, when the frame r6.2 shadow record is
% on this machine, on the real record. Run B beside run A; a run without the stage shows a note, never an error.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.TestData.work = tempname; mkdir(tc.TestData.work);
tc.TestData.out = appPagesFixture('frameStructure', tc.TestData.work);
end

function teardownOnce(tc)
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testSkeletonReader(tc)
S = slSkeletonRead(appPagesFixture('skeleton', tc.TestData.work));
tc.verifyEqual(numel(S.member), 3); tc.verifyEqual(numel(S.hoop), 1); tc.verifyEqual(numel(S.tab), 2); tc.verifyEqual(numel(S.gusset), 1);
tc.verifyEqual(S.meta(strcmp({S.meta.key}, 'set')).text, 'fixture set, with a comma', 'a META value keeps its commas');
tc.verifyEqual(S.point(strcmp({S.point.name}, 'FLBJO_R')).xyz, [0 -560 190]);
tc.verifyEqual(S.member(1).uStatic, 0.60, 'AbsTol', 1e-12); tc.verifyEqual(S.hoop(1).nodes, {'N1_L', 'N1_R'});
tc.verifyEqual(S.counts(strcmp({S.counts.tag}, 'POINT')).n, 14);
end

function testMarkdownReader(tc)
f = fullfile(tc.TestData.work, 'note.md');
fid = fopen(f, 'w');
fprintf(fid, '%s\n', '# Title', '', '## 1. Numbers', '', '| a | b |', '|---|---|', '| **x** | 1 |', '| y | `2` |', '', '## 4. Flags', '', ...
    '**Resolve first**', '', '1. **First flag.** Detail one', '   continues here.', '2. **Second flag:** detail two.', '', '**Measure**', '', '- a bullet');
fclose(fid);
D = slMdRead(f);
tc.verifyEqual(D.title, 'Title'); tc.verifyNumElements(D.tables, 1);
tc.verifyEqual(D.tables(1).columns, {'a', 'b'}); tc.verifyEqual(D.tables(1).rows, {'x', '1'; 'y', '2'});
tc.verifyNumElements(D.items, 3);
tc.verifyEqual(D.items(1).no, 1); tc.verifyEqual(D.items(1).title, 'First flag.'); tc.verifyEqual(D.items(1).text, 'Detail one continues here.');
tc.verifyEqual(D.items(2).group, 'Resolve first'); tc.verifyTrue(isnan(D.items(3).no)); tc.verifyEqual(D.items(3).group, 'Measure');
end

function testViewIsSmallAndComplete(tc)
out = tc.TestData.out; V = viewFrameStructure(out);
[fn, schema] = stageViews('frameStructure');
tc.verifyEqual(func2str(fn), 'viewFrameStructure'); tc.verifyEqual(V.schema, schema);
tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
tc.verifyEqual(sum([V.cases.nGoverned]), numel(out.el.label), 'every element has one governing case');
tc.verifyEqual([V.cases.maxUtil], [0.80 1.20 0.50], 'AbsTol', 1e-12);
tc.verifyEqual(V.cases(2).maxUtilMember, 'N1-N2');
tc.verifyEqual([V.mass.tube_kg, V.mass.gusset_kg, V.mass.total_kg], [3.0 0.16 3.16], 'AbsTol', 1e-12, 'gusset and total: leading number of the META rows');
tc.verifyEqual(V.loadMatrix.F_design_N, 1500 * [2 3 4; 3 4 5]);
tc.verifyEqual(V.gussets(1).xyz, [1000 200 100]); tc.verifyEqual(V.tabRows(2).xyz, [10 -220 100]);
q = {V.summary.quantity}; k = find(startsWith(q, 'largest utilisation WITHOUT gusset credit'), 1);
tc.verifyNotEmpty(k); tc.verifyEqual(V.summary(k).value, 0.95, 'AbsTol', 1e-12, 'the un-gusseted elements are judged without gusset credit');
tc.verifySubstring(V.summary(k).quantity, 'N1_-N2_');
bad = V.flags(~[V.flags.ok]); tc.verifyEqual(sort(unique({bad.kind})), {'model warning', 'pickup plan-angle test', 'record note', 'tab'});
end

function testPageDraws(tc)
V = viewFrameStructure(tc.TestData.out);
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageStructure(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, 'frame rT');
tc.verifyEqual(height(P.ui.members.Data), 4); tc.verifyEqual(height(P.ui.cases.Data), 3);
tc.verifyEqual(height(P.ui.gussets.Data), 1); tc.verifyEqual(height(P.ui.tabTable.Data), 2); tc.verifyEqual(height(P.ui.mounts.Data), 3);
tc.verifyEqual(P.ui.members.Data.util_noGusset', [0.40 1.20 0.95 0.30], 'AbsTol', 1e-12);
tc.verifyFalse(ismember('utilG_B', P.ui.members.Data.Properties.VariableNames), 'no run B: no B columns');
for key = P.ui.colour.ItemsData                           % every colour mode, worst case and one case
    P.ui.colour.Value = key{1}; P.ui.colour.ValueChangedFcn([], []);
    tc.verifyNotEmpty(P.ui.ax3.Children, sprintf('colour mode %s draws', key{1}));
    P.ui.kase.Value = 2; P.ui.kase.ValueChangedFcn([], []); P.ui.kase.Value = 0;
end
P.ui.clsFilter.Value = 'impact'; P.ui.clsFilter.ValueChangedFcn([], []);
tc.verifyEqual(height(P.ui.members.Data), 2, 'class filter');
P.ui.caseMode.Value = 'buck'; P.ui.caseMode.ValueChangedFcn([], []);
P.ui.loadMode.Value = 'F_N'; P.ui.loadMode.ValueChangedFcn([], []);
tc.verifyEqual(P.ui.docTable.Data, {'a', '1'; 'b', '2'});
tc.verifySubstring(strjoin(P.ui.score.Value, ' '), 'fixture score line');
end

function testRunBBesideRunA(tc)
VA = viewFrameStructure(tc.TestData.out);
ob = tc.TestData.out; ob.frame = 'rS'; ob.el.tube{4} = 'N'; ob.el.utilG(2) = 0.75; ob.K.engineIn_NmPerDeg = 700; ob.mass.tube_kg = 2.5;
VB = viewFrameStructure(ob);
store = struct('view', @(id, ~) byRun(id, VA, VB));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageStructure(f); P.render(store, 'A', 'B');
tc.verifySubstring(P.ui.note.Text, 'B: frame rS');
T = P.ui.members.Data;
tc.verifyEqual(T.tube_B{4}, 'N'); tc.verifyEqual(T.utilG_B(2), 0.75, 'AbsTol', 1e-12);
S = P.ui.summary.Data; k = find(strcmp(S.quantity, 'torsional stiffness, engine in'), 1);
tc.verifyEqual(S.A{k}, '800'); tc.verifyEqual(S.B{k}, '700');
tc.verifyTrue(ismember('B', P.ui.kTable.Data.Properties.VariableNames));
end

function testRunWithoutTheStageShowsANote(tc)
store = struct('view', @(~, ~) deal([], 'unknown-stage'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageStructure(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, 'Stage frameStructure: unknown-stage');
tc.verifyEqual(height(P.ui.members.Data), 0);
end

function testRealFrameRecord(tc)
% the frame r6.2 record of 19 Nov 2026 (shadow files; skipped on a checkout that does not have them)
root = suiteRoot(); rec = fullfile(root, 'runs', '_dev', 'frame2', 'r6p2_final.mat');
tc.assumeTrue(isfile(rec) && isfile(fullfile(root, 'runs', '_dev', 'cadpack', 'frame', 'MR003_frame_r6p2_skeleton.csv')), 'frame r6.2 shadow record not on this machine');
tc.assumeEqual(exist('bfeBuild', 'file'), 2, 'bfeBuild (shadow frame tools, runs/_dev/frame) is not on the path');
def = stageFrameStructure(); rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', root);
spec = struct('kind', 'struct', 'id', 'MR003A', 'hash', 'x');
out = stageFrameStructure(spec, def.inputs(spec, struct(), struct(), rc), rc);
L = load(rec); r = L.r62;
g = def.gate(out); tc.verifyTrue(g.pass, g.message); tc.verifyTrue(all([out.crossCheck.ok]));
tc.verifyEqual(numel(out.el.label), 101); tc.verifyEqual(numel(out.cases), 14);
tc.verifyEqual(sum(out.el.mass_kg), r.tubeKg, 'RelTol', 1e-12, 'element masses add up to the stored tube mass');
tc.verifyEqual(out.K.engineIn_NmPerDeg, r.R.K); tc.verifyEqual(out.K.engineOut_NmPerDeg, r.Rn.K);
tc.verifyEqual(max(out.el.utilG), r.o.worst, 'AbsTol', 1e-12);
V = viewFrameStructure(out);
tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
tc.verifyEqual(size(V.loadMatrix.F_N), [28 14]); tc.verifyFalse(any(isnan(V.loadMatrix.F_N(:))), 'every pickup has a force in every load case');
tc.verifyEqual(numel(V.gussets), numel(out.skeleton.gusset)); tc.verifyFalse(any(isnan(vertcat(V.gussets.xyz)), 'all'));
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageStructure(f); P.render(store, 'A', '');
tc.verifyEqual(height(P.ui.members.Data), 101); tc.verifyEqual(height(P.ui.cases.Data), 14);
end

function testRealFrameRecordR63b(tc)
% the FINAL frame r6.3b record of 20 Nov 2026 (struct r63b: torsion from mhbTorsion, no split / views / pickupTest;
% export model Me without the engine and plate classes); skipped on a checkout that does not have the shadow files
root = suiteRoot(); rec = fullfile(root, 'runs', '_dev', 'frame2', 'r6p3b_final.mat');
sk = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\MR003_frame_r6p3b_skeleton.csv';
T3 = fullfile(root, 'runs', '_dev', 'cadpack', 'tabs_r6p3b');
tc.assumeTrue(isfile(rec) && isfile(sk) && isfile(fullfile(T3, 'tabs.csv')), 'frame r6.3b record / skeleton / tabs not on this machine');
tc.assumeEqual(exist('bfeBuild', 'file'), 2, 'bfeBuild (shadow frame tools, runs/_dev/frame) is not on the path');
def = stageFrameStructure(); rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', root);
spec = struct('kind', 'struct', 'id', 'MR003A', 'hash', 'x');
so = struct('frameFile', rec, 'skeletonFile', sk, 'membersFile', '', 'tabsFile', fullfile(T3, 'tabs.csv'), 'pickupLoadsFile', '', ...
    'tabsDocFile', fullfile(T3, 'tabs.md'), 'scoreFile', '', 'consoleFile', '');
out = stageFrameStructure(spec, def.inputs(spec, struct(), so, rc), rc);
L = load(rec, 'r63b'); r = L.r63b;
g = def.gate(out); tc.verifyTrue(g.pass, g.message); tc.verifyTrue(all([out.crossCheck.ok]), strjoin({out.crossCheck(~[out.crossCheck.ok]).check}, ' | '));
tc.verifySubstring(out.frame, 'r6.3b');
tc.verifyEqual(numel(out.cases), 14);
tc.verifyEqual(sum(out.el.mass_kg), r.tubeKg, 'RelTol', 1e-12, 'element masses add up to the stored tube mass');
tc.verifyEqual(out.K.engineIn_NmPerDeg, r.R.K); tc.verifyEqual(out.K.engineOut_NmPerDeg, r.Rn.K);
tc.verifyEqual(out.mass.hotEnds, r.hot);
V = viewFrameStructure(out); tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
tc.verifyEmpty(V.loadMatrix.F_N, 'no per-case pickup loads in the r6.3b tab pack: the matrix stays empty');
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageStructure(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, 'r6.3b');
tc.verifyEqual(height(P.ui.members.Data), numel(out.el.label)); tc.verifyEqual(height(P.ui.cases.Data), 14);
tc.verifyEqual(height(P.ui.tabTable.Data), height(out.tabs));
for key = P.ui.colour.ItemsData
    P.ui.colour.Value = key{1}; P.ui.colour.ValueChangedFcn([], []);
    tc.verifyNotEmpty(P.ui.ax3.Children, sprintf('colour mode %s draws', key{1}));
end
end

function [V, st] = byRun(id, VA, VB)
st = 'ok'; if strcmp(id, 'B'), V = VB; else, V = VA; end
end
