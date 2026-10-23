% drives the Optimizer page modes with quick budgets (desktop session) and saves screenshots
cd('C:\Users\yoges\Documents\FSAE_SimSuite'); close all force; setup;
logf = 'tests/results/app_opt_drive.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
app = FSAE_SimSuite(carDefault()); app.onSolveKinematics('standard'); lg('app built');
app.showPage('Optimizer'); app.ui.optQuick.Value = true;
app.ui.optMode.Value = 'Setup'; app.ui.optEvents.Value = 'Skidpad + Autocross'; app.ui.optEvals.Value = 12; app.ui.optStab.Value = 'stability: off';
t0 = tic; app.onRunOptimizer(); r = app.optResult.result; lg(sprintf('setup mode %.0f s: J %.3f -> %.3f accepted %d', toc(t0), r.J0, r.J, r.accepted)); drawnow; pause(0.5);
app.screenshot('tests/results/app_opt_setup.png'); lg('shot setup');
app.ui.optMode.Value = 'Dampers';
t0 = tic; app.onRunOptimizer(); r = app.optResult.result; lg(sprintf('damper mode %.0f s: LS %d HS %.1f score %.2f -> %.2f', toc(t0), r.best.lsClicks, r.best.hsTurns, r.base.score, r.best.score)); drawnow; pause(0.5);
app.screenshot('tests/results/app_opt_dampers.png'); lg('shot dampers');
app.ui.optMode.Value = 'Corner geometry'; app.ui.optSwarm.Value = 8; app.ui.optIters.Value = 4;
t0 = tic; app.onRunOptimizer(); r = app.optResult; lg(sprintf('corner mode %.0f s: cost %.3f -> %.3f bumpSteer %.3f -> %.3f steer %.1f -> %.1f', toc(t0), r.baselineCost, r.result.cost, r.baselineDiag.bumpSteerDegPerMm, r.result.diag.bumpSteerDegPerMm, r.baselineDiag.maxSteerOuterDeg, r.result.diag.maxSteerOuterDeg)); drawnow; pause(0.5);
app.screenshot('tests/results/app_opt_corner.png'); lg('shot corner');
delete(app);
catch ME
lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
