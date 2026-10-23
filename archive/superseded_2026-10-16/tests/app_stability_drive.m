% drives the Stability page of the app and saves screenshots (run in a desktop session)
cd('C:\Users\yoges\Documents\FSAE_SimSuite'); close all force; setup;
app = FSAE_SimSuite(carDefault()); app.onSolveKinematics('quick');
app.showPage('Stability'); app.ui.stabQuick.Value = false; app.ui.stabSpeeds.Value = '10 15 20';
t0 = tic; app.onRunStability(); tRun = toc(t0);
S = app.stability; save('tests/results/app_stability_drive.mat', 'S');
fid = fopen('tests/results/app_stability_drive.txt', 'w');
fprintf(fid, 'run %.1f s, rows %d, usedMex %d\n', tRun, height(S.summary), S.usedMex);
T = S.summary; for i = 1:height(T), fprintf(fid, '%-58s %9.2f %-8s %s\n', T.Metric{i}, T.Value(i), T.Unit{i}, T.Verdict{i}); end
for k = 1:numel(S.findings), fprintf(fid, '* %s\n', S.findings{k}); end
fclose(fid);
tabs = app.ui.stabTabs.Children; names = {'summary', 'mmm', 'step', 'slalom', 'trail'};
for k = 1:numel(tabs)
    app.ui.stabTabs.SelectedTab = tabs(k); app.onStabTab(); drawnow; pause(0.5);
    app.screenshot(sprintf('tests/results/app_stability_%s.png', names{k}));
end
app.ui.stabTabs.SelectedTab = tabs(4); app.ui.stabSlalomDD.Value = app.ui.stabSlalomDD.Items{end}; app.refreshSlalom(); drawnow; pause(0.5);
app.screenshot('tests/results/app_stability_slalom_max.png');
app.ui.stabTabs.SelectedTab = tabs(5); app.ui.stabTrailDD.Value = app.ui.stabTrailDD.Items{end}; app.refreshTrail(); drawnow; pause(0.5);
app.screenshot('tests/results/app_stability_trail_late.png');
fid = fopen('tests/results/app_stability_drive_done.txt', 'w'); fprintf(fid, 'done %s\n', char(datetime('now'))); fclose(fid);
delete(app);
