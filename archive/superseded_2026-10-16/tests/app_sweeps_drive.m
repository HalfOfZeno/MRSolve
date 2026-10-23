% drives the Sweeps page (desktop session): 2-D map + global LHS + hardpoint rows
cd('C:\Users\yoges\Documents\FSAE_SimSuite'); close all force; setup;
app = FSAE_SimSuite(carDefault()); app.onSolveKinematics('quick');
app.showPage('Sweeps');
app.ui.sweepHp.Value = true; app.refreshSweepTable();
T = app.ui.sweepTable.Data; T.Sweep(:) = false;
T.Sweep(T.Path == "mass.car_kg") = true; T.Sweep(T.Path == "setup.arbFront_NmPerDeg") = true;
app.ui.sweepTable.Data = T;
app.ui.sweepMode.Value = '2-D map'; app.ui.sweepEvent.Value = 'Skidpad'; app.ui.sweepN.Value = 3;
app.onRunSweep(); drawnow; pause(0.5); app.screenshot('tests/results/app_sweeps_map.png');
T = app.ui.sweepTable.Data; T.Sweep(:) = false;
T.Sweep(T.Path == "mass.car_kg") = true; T.Sweep(T.Path == "tires.pDy1") = true; T.Sweep(T.Path == "geometry.hpFront.tie.inner0(3)") = true;
app.ui.sweepTable.Data = T;
app.ui.sweepMode.Value = 'Global (LHS)'; app.ui.sweepEvent.Value = 'Skidpad'; app.ui.sweepN.Value = 8;
app.onRunSweep(); drawnow; pause(0.5); app.screenshot('tests/results/app_sweeps_global.png');
fid = fopen('tests/results/app_sweeps_drive_done.txt', 'w'); fprintf(fid, '%s\n%s\n', char(datetime('now')), app.ui.sweepInfo.Text); fclose(fid);
delete(app);
