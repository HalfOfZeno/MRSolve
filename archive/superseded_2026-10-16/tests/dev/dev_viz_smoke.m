% dev smoke test of the app visualisations (headless): writes PNGs to tests/dev/out
setup(); here = fileparts(mfilename('fullpath')); out = fullfile(here, 'out'); if ~exist(out, 'dir'), mkdir(out); end
car = carDerive(carDefault(), 'standard');
all = runAllEvents(car);
veh = all.veh; ggv = all.ggv;
f = figure('Position', [50 50 1500 800], 'Visible', 'off'); vizKinematicsDashboard(f, car.derived); exportgraphics(f, fullfile(out, 'kin_dashboard.png'), 'Resolution', 110); close(f);
f = figure('Position', [50 50 1200 450], 'Visible', 'off'); t = tiledlayout(f, 1, 2); ax = nexttile(t); vizClearanceHeatmap(ax, carHardpoints(car), car.derived.packagingFront, [-car.derived.strokeFront.usableDroopMm car.derived.strokeFront.usableBumpMm]);
[~, hpR] = carHardpoints(car); ax = nexttile(t); vizClearanceHeatmap(ax, hpR, car.derived.packagingRear, [-car.derived.strokeRear.usableDroopMm car.derived.strokeRear.usableBumpMm]); exportgraphics(f, fullfile(out, 'clearance.png'), 'Resolution', 110); close(f);
f = figure('Position', [50 50 1400 900], 'Visible', 'off'); t = tiledlayout(f, 2, 2);
ax = nexttile(t); vizTrackMap(ax, all.autocross.track, all.autocross.res, 'speed');
ax = nexttile(t); vizGGOnEnvelope(ax, all.autocross.res, ggv);
ax = nexttile(t); vizGGVSurface(ax, ggv);
ax = nexttile(t); vizBalance(ax, ggv, veh); exportgraphics(f, fullfile(out, 'lapsim.png'), 'Resolution', 100); close(f);
f = figure('Position', [50 50 1100 900], 'Visible', 'off'); vizTelemetryStack(f, all.autocross.res, veh); exportgraphics(f, fullfile(out, 'telemetry.png'), 'Resolution', 100); close(f);
f = figure('Position', [50 50 1400 450], 'Visible', 'off'); vizPowertrain(f, veh); exportgraphics(f, fullfile(out, 'powertrain.png'), 'Resolution', 100); close(f);
f = figure('Position', [50 50 1500 420], 'Visible', 'off'); vizTires(f, veh.tire); exportgraphics(f, fullfile(out, 'tires.png'), 'Resolution', 100); close(f);
f = figure('Position', [50 50 700 400], 'Visible', 'off'); ax = axes(f); vizPointsBar(ax, all); exportgraphics(f, fullfile(out, 'points.png'), 'Resolution', 100); close(f);
f = figure('Position', [50 50 900 700], 'Visible', 'off'); ax = axes(f); [hpF, ~] = carHardpoints(car); vizCornerScene(ax, hpF, carToVp(car), 8, -10); exportgraphics(f, fullfile(out, 'corner.png'), 'Resolution', 100); close(f);
f = figure('Position', [50 50 1100 700], 'Visible', 'off'); ax = axes(f); vizCarScene(ax, car, 1.2); exportgraphics(f, fullfile(out, 'car.png'), 'Resolution', 100); close(f);
disp('viz smoke done');
