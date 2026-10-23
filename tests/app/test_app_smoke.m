function tests = test_app_smoke
%TEST_APP_SMOKE Build the app, drive every page programmatically, close it.
% Skipped when no desktop/figure windows are available (e.g. matlab -batch).
tests = functiontests(localfunctions);
end

function testBuildAndDrivePages(testCase)
assumeTrue(testCase, usejava('desktop') && feature('ShowFigureWindows'), 'needs an interactive desktop');
app = FSAE_SimSuite(carDefault());
cleaner = onCleanup(@() delete(app)); %#ok<NASGU>
verifyTrue(testCase, isvalid(app.fig));
app.onSolveKinematics('quick');
verifyTrue(testCase, isfield(app.car, 'derived'));
for p = {'Suspension', 'Tires', 'Powertrain', 'Aero', 'Track', 'Lap Sim', 'Stability', 'Sweeps', 'Optimizer', 'Rules', 'Vehicle'}
    app.showPage(p{1});
end
app.onBuildTrack();
app.onCheckRules();
verifyTrue(testCase, app.rulesReport.allPass);
app.onRunLapSim();                      % 'All four' by default, qss
verifyTrue(testCase, isfield(app.results, 'summary'));
verifyFalse(testCase, app.stale.lap);
% the model switch: one event on the transient solver, traces on the Transient tab
app.showPage('Lap Sim');
app.ui.modelDD.Value = 'transient'; app.ui.eventDD.Value = 'Skidpad';
app.onRunLapSim();
verifyEqual(testCase, app.results.model, 'transient');
verifyTrue(testCase, isfield(app.results.res, 'transient'));
verifyGreaterThan(testCase, numel(app.ui.transPanel.Children), 0);
app.ui.modelDD.Value = 'qss'; app.ui.eventDD.Value = 'All four';
% the stability page (quick mode)
app.showPage('Stability');
app.ui.stabQuick.Value = true; app.ui.stabSpeeds.Value = '12 16';
app.onRunStability();
verifyTrue(testCase, ~isempty(app.stability) && istable(app.stability.summary));
verifyGreaterThan(testCase, size(app.ui.stabTable.Data, 1), 10);
app.refreshMmm(); app.refreshStep(); app.refreshSlalom(); app.refreshTrail();
end
