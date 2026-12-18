function tests = test_page_export
%TEST_PAGE_EXPORT Export / CAD page (M3, 20 Nov 2026), headless: the CAD package manifest stage (stageCadPackage) run
% on a small package written into a temporary folder, its view and the page. Run B beside run A (a changed file is
% marked); a run without the stage shows a note, never an error.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
work = tempname; tc.TestData.work = work;
pk = fullfile(work, 'pkg'); src = fullfile(work, 'src'); mkdir(fullfile(pk, '1_frame')); mkdir(fullfile(pk, '2_tabs')); mkdir(src);
sk = appPagesFixture('skeleton', src);                                      % working copy of the skeleton
copyfile(sk, fullfile(pk, '1_frame', 'FIX_skeleton.csv'));                  % package copy: identical
put(fullfile(src, 'tabs.csv'), {'pickup,side', 'FLFAI,L'});
put(fullfile(pk, '2_tabs', 'tabs.csv'), {'pickup,side', 'FLFAI,R'});        % package copy: DIFFERENT from the working copy
put(fullfile(pk, '2_tabs', 'only_here.txt'), {'no working copy'});
put(fullfile(pk, '0_README_index.md'), {'# Package index r0', '', '## 1. Numbers', '', '| | Value |', '|---|---|', '| Frame | 3.16 kg |', '', ...
    '## 4. Flags, most important first', '', '**Resolve in CAD before cutting**', '', '1. **Rocker brackets are not designed.** Plain ears overload', ...
    '   the host wall.', '2. **Bulkhead:** build 349 high.', '', '**Measure on the real parts**', '', '- Engine: front boss thread.'});
tc.TestData.pk = pk; tc.TestData.src = src;
tc.TestData.rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', work);
tc.TestData.spec = struct('kind', 'struct', 'id', 'FIXA', 'hash', 'x');
def = stageCadPackage();
[in, key] = def.inputs(tc.TestData.spec, struct(), struct('packageDir', pk, 'sourceDir', src), tc.TestData.rc);
tc.TestData.in = in; tc.TestData.key = key;
tc.TestData.out = stageCadPackage(tc.TestData.spec, in, tc.TestData.rc);
end

function teardownOnce(tc)
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testStageReadsThePackage(tc)
out = tc.TestData.out; def = stageCadPackage();
tc.verifyEqual(out.totals.nFiles, 4);
tc.verifyEqual({out.files.path}, {'0_README_index.md', '1_frame/FIX_skeleton.csv', '2_tabs/only_here.txt', '2_tabs/tabs.csv'});
tc.verifyEqual([out.files.sameAsSource], [NaN 1 NaN 0], 'identical / no working copy / different');
tc.verifyEqual(out.index.file, '0_README_index.md'); tc.verifyEqual(out.index.title, 'Package index r0');
tc.verifyEqual([out.flags.no], [1 2 NaN]); tc.verifyEqual(out.flags(1).title, 'Rocker brackets are not designed.');
tc.verifyEqual(out.flags(1).text, 'Plain ears overload the host wall.'); tc.verifyEqual(out.flags(3).group, 'Measure on the real parts');
tc.verifyEqual(out.skeletons(1).file, '1_frame/FIX_skeleton.csv');
g = def.gate(out); tc.verifyTrue(g.pass); tc.verifyNumElements(g.warnings, 1, 'a file that differs from its working copy is a warning');
s = def.summary(out); tc.verifyEqual(s.nNumberedFlags, 2);
end

function testPackageDirIsRequiredAndKeyFollowsContent(tc)
def = stageCadPackage();
tc.verifyError(@() def.inputs(tc.TestData.spec, struct(), struct(), tc.TestData.rc), 'MRSolve:cadPackage:packageDir');
f = fullfile(tc.TestData.pk, '2_tabs', 'only_here.txt'); old = fileread(f); c = onCleanup(@() put(f, {strtrim(old)}));
put(f, {'changed'});
[~, key2] = def.inputs(tc.TestData.spec, struct(), struct('packageDir', tc.TestData.pk, 'sourceDir', tc.TestData.src), tc.TestData.rc);
tc.verifyNotEqual(key2.package, tc.TestData.key.package, 'a changed package file changes the cache key');
end

function testViewAndPage(tc)
V = viewCadPackage(tc.TestData.out);
[fn, schema] = stageViews('cadPackage');
tc.verifyEqual(func2str(fn), 'viewCadPackage'); tc.verifyEqual(V.schema, schema);
tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
tc.verifyEqual({V.files.sameAsSource}, {'', 'yes', '', 'NO'});
tc.verifyEqual([V.flagGroups.nItems], [2 1]);
store = struct('view', @(~, ~) deal(V, 'ok'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageExport(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, '4 files'); tc.verifySubstring(P.ui.note.Text, '2 numbered flags'); tc.verifySubstring(P.ui.note.Text, '1 DIFFER');
tc.verifyEqual(height(P.ui.flags.Data), 3); tc.verifyEqual(P.ui.flags.Data.no', {'1', '2', ''});
P.ui.group.Value = 1; P.ui.group.ValueChangedFcn([], []);
tc.verifyEqual(height(P.ui.flags.Data), 2, 'group filter');
tc.verifyEqual(height(P.ui.files.Data), 4); tc.verifyEqual(P.ui.docTable.Data, {'Frame', '3.16 kg'});
tc.verifyEqual(sum(P.ui.skel.Data.rows), 32, 'every non-comment row of the fixture skeleton is counted');
tc.verifyNotEmpty(P.ui.axSkel.Children);
end

function testRunBMarksChangedFiles(tc)
VA = viewCadPackage(tc.TestData.out);
ob = tc.TestData.out; ob.files(4).md5 = repmat('0', 1, 32); ob.files(3) = [];
VB = viewCadPackage(ob);
store = struct('view', @(id, ~) byRun(id, VA, VB));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageExport(f); P.render(store, 'A', 'B');
tc.verifyEqual(P.ui.files.Data.against_run_B', {'same', 'same', 'not in B', 'CHANGED'});
end

function testRunWithoutTheStageShowsANote(tc)
store = struct('view', @(~, ~) deal([], 'unknown-stage'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageExport(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.note.Text, 'Stage cadPackage: unknown-stage');
tc.verifyEqual(height(P.ui.files.Data), 0);
end

function put(f, lines)
fid = fopen(f, 'w'); fprintf(fid, '%s\n', lines{:}); fclose(fid);
end

function [V, st] = byRun(id, VA, VB)
st = 'ok'; if strcmp(id, 'B'), V = VB; else, V = VA; end
end
