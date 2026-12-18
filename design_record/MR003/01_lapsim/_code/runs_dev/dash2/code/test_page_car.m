function tests = test_page_car
%TEST_PAGE_CAR Car / spec page (20 Nov 2026), headless: the design-record import (stageDesignRecords) on a markdown note
% and a CSV list written into a temporary folder (invented content), its view and the page; run B marks a changed file;
% a run without the stage shows a note, never an error.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
w = tempname; mkdir(w); tc.TestData.work = w;
md = fullfile(w, 'note.md'); fid = fopen(md, 'w');
fprintf(fid, '%s\n', '# Fixture note r0', '', '## 1. Numbers', '', '| item | value |', '|---|---|', '| mass | 31.8 kg |', '| K | 947 |', '', ...
    '## 2. Flags', '', '1. **First flag.** Detail one.', '2. **Second flag:** detail two.', '- a bullet');
fclose(fid);
cs = fullfile(w, 'parts.csv'); fid = fopen(cs, 'w'); fprintf(fid, '%s\n', 'group,name,mass_kg', 'wishbones,FL_WB_1,0.031', 'uprights,UP_1,'); fclose(fid);
tc.TestData.R = {'fixture note', md; 'fixture parts list', cs};
tc.TestData.rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', w, 'root', w);
tc.TestData.spec = struct('kind', 'struct', 'id', 'FIXA', 'hash', 'x');
d = stageDesignRecords();
tc.TestData.out = stageDesignRecords(tc.TestData.spec, d.inputs(tc.TestData.spec, struct(), struct('records', {tc.TestData.R}), tc.TestData.rc), tc.TestData.rc);
end

function teardownOnce(tc)
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testStageCarriesTheFilesWordForWord(tc)
out = tc.TestData.out; d = stageDesignRecords(); r = out.records;
tc.verifyNumElements(r, 2); tc.verifyEqual(r(1).title, 'Fixture note r0');
tc.verifyEqual(r(1).tables(1).rows, {'mass', '31.8 kg'; 'K', '947'});
tc.verifyEqual([r(1).items.no], [1 2 NaN]); tc.verifyEqual(r(1).items(1).title, 'First flag.');
tc.verifyEqual(r(2).tables(1).columns, {'group', 'name', 'mass_kg'}); tc.verifyEqual(r(2).tables(1).rows, {'wishbones', 'FL_WB_1', '0.031'; 'uprights', 'UP_1', ''});
tc.verifyEqual(numel(r(1).md5), 32); tc.verifyTrue(d.gate(out).pass);
bad = tc.TestData.R; bad{2, 2} = fullfile(tc.TestData.work, 'missing.csv');
tc.verifyError(@() d.inputs(tc.TestData.spec, struct(), struct('records', {bad}), tc.TestData.rc), 'MRSolve:designRecords:file');
end

function testViewAndPage(tc)
V = viewDesignRecords(tc.TestData.out);
[fn, schema] = stageViews('designRecords'); tc.verifyEqual(func2str(fn), 'viewDesignRecords'); tc.verifyEqual(V.schema, schema);
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageCar(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, '2 design records');
tc.verifyEqual(height(P.ui.list.Data), 2); tc.verifyEqual(P.ui.docTable.Data, {'mass', '31.8 kg'; 'K', '947'}); tc.verifyEqual(height(P.ui.items.Data), 3);
P.ui.record.Value = 2; P.ui.record.ValueChangedFcn([], []);
tc.verifyEqual(size(P.ui.docTable.Data), [2 3]); tc.verifyEqual(height(P.ui.items.Data), 0);
end

function testRunBMarksAChangedFile(tc)
VA = viewDesignRecords(tc.TestData.out); ob = tc.TestData.out; ob.records(2).md5 = repmat('0', 1, 32); VB = viewDesignRecords(ob);
store = struct('view', @(id, ~) byRun(id, VA, VB));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageCar(f); P.render(store, 'A', 'B');
tc.verifyEqual(P.ui.list.Data.against_run_B', {'same', 'CHANGED'});
end

function testRunWithoutTheStageShowsANote(tc)
store = struct('view', @(~, ~) deal([], 'unknown-stage'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageCar(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, 'Stage designRecords: unknown-stage'); tc.verifyEqual(height(P.ui.list.Data), 0);
end

function [V, st] = byRun(id, VA, VB)
st = 'ok'; if strcmp(id, 'B'), V = VB; else, V = VA; end
end
