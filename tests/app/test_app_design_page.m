function tests = test_app_design_page
%TEST_APP_DESIGN_PAGE The Design page (MR003 / MR004 frame pipeline, 4 Nov 2026): build the app with its window
% hidden, open the Design page and every sub-tab on the default reports/<NAME>/ design folder, drive the controls
% (build tolerance off, pipeline-CSV sources, member colour modes, a points edit, the CAD export to a temp file),
% close it. A viz/app function that is not written yet draws "viz pending" and does not fail the test; a viz that
% exists but errors is logged, not failed (the dashboards are their own module's contract). Optimise members is
% pressed only while optimizeFrameMembers does NOT exist (the pending path): an optimiser run is not a smoke test.
% Skipped when no figure windows are available (e.g. matlab -batch).
tests = functiontests(localfunctions);
end

function testDesignPage(testCase)
assumeTrue(testCase, feature('ShowFigureWindows') ~= 0, 'needs figure windows (uifigure)');
vis = get(groot, 'DefaultFigureVisible');
restoreVis = onCleanup(@() set(groot, 'DefaultFigureVisible', vis)); %#ok<NASGU>
set(groot, 'DefaultFigureVisible', 'off');          % the app has no hidden option: its uifigure takes the default
app = MRSolveLegacyApp(carDefault());
set(groot, 'DefaultFigureVisible', vis);            % only the app window is hidden
cleaner = onCleanup(@() delete(app)); %#ok<NASGU>
verifyTrue(testCase, isvalid(app.fig));
verifyEqual(testCase, char(app.fig.Visible), 'off');
verifyEmpty(testCase, app.design, 'the Design page must stay lazy until it is shown');
app.showPage('Design');
assumeNotEmpty(testCase, app.design.folder, 'no reports/<NAME>/<NAME>_layout.mat design folder');
[keys, titles] = MRSolveLegacyApp.dsTabList();
for k = 1:numel(titles)
    app.showDesignTab(titles{k});
    verifyEqual(testCase, app.ui.dsTabs.SelectedTab.Title, titles{k});
    verifyNotEqual(testCase, app.design.status.(keys{k}), 'error', sprintf('%s: %s', titles{k}, app.ui.dsLbl.(keys{k}).Text));
    verifyTrue(testCase, app.design.drawn.(keys{k}), titles{k});
end
% Points: four events + Efficiency + Total from fsScore2027 on stage1j.mat; an edited time moves the points
Pt = app.design.points; [P0, ~] = fsScore2027(Pt.T, Pt.Tmin);
verifySize(testCase, app.ui.dsPtsTable.Data, [6 6]);
if all(isfinite(Pt.T)), verifyEqual(testCase, app.ui.dsPtsTable.Data{4, 5} + sum(cell2mat(app.ui.dsPtsTable.Data(1:3, 5))), P0, 'AbsTol', 1e-9); end
app.design.points.T(3) = Pt.T(3) - 1; app.drawDsPoints();
if all(isfinite(Pt.T)), verifyGreaterThan(testCase, app.ui.dsPtsTable.Data{3, 5}, fsScoreOf(Pt.T(3), Pt.Tmin, 3)); end
% Frame rules: live with / without the build tolerance (the margin column drops by it), then the pipeline CSV
app.showDesignTab('Frame rules');
withTol = app.design.rules; verifyTrue(testCase, ismember('margin', withTol.Properties.VariableNames));
app.ui.dsRulesTol.Value = false; app.redrawDesignTab(); noTol = app.design.rules;
verifyEqual(testCase, height(noTol), height(withTol));
verifyTrue(testCase, all(noTol.margin <= withTol.margin + 1e-12) && any(noTol.margin < withTol.margin));
app.ui.dsRulesSrc.Value = app.ui.dsRulesSrc.Items{2}; app.redrawDesignTab();
verifyNotEqual(testCase, app.design.status.rules, 'error', app.ui.dsLbl.rules.Text);
verifyGreaterThan(testCase, height(app.design.rules), 0);
% Weldability: the pipeline CSV
app.showDesignTab('Weldability');
app.ui.dsWeldSrc.Value = app.ui.dsWeldSrc.Items{2}; app.redrawDesignTab();
verifyNotEqual(testCase, app.design.status.weld, 'error', app.ui.dsLbl.weld.Text);
% Frame members: the beam FE until the optimiser exists; every colour mode draws
app.showDesignTab('Frame members');
% 15 Nov 2026 (Step 2, data dependency): the beam FE needs the design folder's frame model; reports/ is untracked since
% the refactor (recoverable at tag refactor-baseline) and the Design page retires at dashboard milestone M5
assumeTrue(testCase, isstruct(app.design.fe), 'no frame model in the design folder (reports/ untracked; page retires at M5)');
verifyGreaterThan(testCase, app.design.fe.K_NmPerDeg, 0);
for m = app.ui.dsMembersMode.Items, app.ui.dsMembersMode.Value = m{1}; app.drawDsMembers(); end
if exist('optimizeFrameMembers', 'file') ~= 2
    app.onDsOptimizeMembers(); verifyEqual(testCase, app.design.status.members, 'pending');
end
% Packaging: one placed / unplaced row per envelope, lo / hi as 1 x 3
app.showDesignTab('Packaging');
verifyTrue(testCase, istable(app.design.pkg) && all(ismember({'name', 'lo', 'hi'}, app.design.pkg.Properties.VariableNames)));
verifyEqual(testCase, size(app.design.pkg.lo, 2), 3);
% CAD export into a temp file (the button's dialog is skipped by passing the file)
app.showDesignTab('CAD export');
f = [tempname '.txt']; c2 = onCleanup(@() deleteIfThere(f)); %#ok<NASGU>
app.onDsExport(f);
verifyNotEqual(testCase, app.design.status.cad, 'error', app.ui.dsLbl.cad.Text);
verifyTrue(testCase, isfile(f));
verifyGreaterThan(testCase, height(app.ui.dsTabTable.Data), 0);
% viz functions written elsewhere: report, do not fail
if ~isempty(app.design.vizErrors), fprintf('test_app_design_page: viz errors (not failed): %s\n', strjoin(app.design.vizErrors, ' | ')); end
end

function p = fsScoreOf(t, Tmin, k)
T = Tmin; T(k) = t; [~, per] = fsScore2027(T, Tmin); p = per(k);
end

function deleteIfThere(f)
if isfile(f), delete(f); end
end
