%% RUN_ALL_EVENTS  Headless run of the four dynamic events + D.9-D.13 points.
%
% The suite's replacement for the old main_FSAE_LTS driver (16 Oct 2026):
% everything goes through lapsim/runAllEvents.m, the same function the app,
% the sweeps and the optimizers call, so this script can never disagree
% with them. Run from anywhere after setup().
%
%   car   = carDefault()          the team car (hardpoints -> kinematics -> QSS)
%   bench = competition benchmarks: every event score needs the field's best
%           time at THAT competition (and Efficiency the best CO2 / Efficiency
%           Factor), which no simulation of one car can supply. Leave bench
%           empty for raw times, or fill it with real / what-if numbers:
%             bench.accel.Tmin = 4.1;  bench.endurance.Tmin = 1450;   % TOTAL time
%             bench.efficiency = struct('Tmin', 1450, 'LapTotal_Tmin', 22, ...
%                 'CO2min', 3.1, 'LapTotal_CO2min', 22, 'EfficiencyFactor_max', 0.9);
setup();
car = carDerive(carDefault(), 'full');
bench = struct();

fprintf('\n=== FSAE_SimSuite: all dynamic events, %s ===\n', car.meta.hardpointSet);
all = runAllEvents(car, bench, struct('progress', @(f, msg) fprintf('  [%3.0f %%] %s\n', 100*f, msg)));

%% Times (the rule bands are the ones D.11.1.1 / D.12.2.2 give for course design)
fprintf('\nAcceleration (D.9):  %.3f s, exit %.1f km/h\n', all.accel.res.lap_time, all.accel.res.top_speed*3.6);
fprintf('Skidpad (D.10):      %.3f s per lap\n', all.skidpad.res.lap_time);
fprintf('Autocross (D.11):    %.3f s, avg %.1f km/h (band 40-48), top %.1f km/h\n', all.autocross.res.lap_time, ...
    all.autocross.res.length/all.autocross.res.lap_time*3.6, all.autocross.res.top_speed*3.6);
fprintf('Endurance (D.12):    %.3f s per lap, avg %.1f km/h (band 48-57), %d laps -> %.1f min total\n', ...
    all.endurance.res.lap_time, all.endurance.res.length/all.endurance.res.lap_time*3.6, ...
    all.endurance.n_laps, all.endurance.total_time_s/60);
eff = all.endurance.eff;
fprintf('Efficiency (D.13):   %.3f L/lap, %.2f kg CO2/100 km (limit 60.06)\n', eff.fuel_L_per_lap, eff.CO2_kg_per_100km);
if isempty(all.total.missing)
    fprintf('TOTAL dynamic points: %.1f / %d\n', all.total.sum, all.total.max_possible);
else
    fprintf('Points need bench data for: %s (max possible %d)\n', strjoin(all.total.missing, ', '), all.total.max_possible);
end
disp(all.summary);

%% Plots (the app's own tiles, so the figures match the Lap Sim page)
f = figure('Name', 'Autocross telemetry', 'Color', 'w', 'Position', [50 50 1200 800]);
vizTelemetryStack(f, all.autocross.res, all.veh);
f2 = figure('Name', 'Envelope use / balance / points', 'Color', 'w', 'Position', [80 80 1500 450]);
t = tiledlayout(f2, 1, 3);
vizGGOnEnvelope(nexttile(t), all.autocross.res, all.ggv);
vizBalance(nexttile(t), all.ggv, all.veh);
vizPointsBar(nexttile(t), all);
f3 = figure('Name', 'Endurance lap, speed', 'Color', 'w', 'Position', [110 110 900 700]);
vizTrackMap(axes(f3), all.endurance.track, all.endurance.res, 'speed');

%% Save next to this script
resultsDir = fullfile(fileparts(mfilename('fullpath')), 'results');
if ~exist(resultsDir, 'dir'), mkdir(resultsDir); end
save(fullfile(resultsDir, 'all_events.mat'), 'car', 'all', 'bench');
fprintf('Saved examples/results/all_events.mat\n');
