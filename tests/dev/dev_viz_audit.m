% dev_viz_audit (24 Oct 2026): render every dashboard headless to PNG so a human can check it
warning('off', 'all');
out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24', 'viz_audit'); if ~isfolder(out), mkdir(out); end
S = load(fullfile(fileparts(out), 'setup_fresh.mat'), 'car'); car = carDerive(S.car);
all = runAllEvents(car, benchFromCar(car)); veh = all.veh; ggv = all.ggv;
mk = @(name) figure('Visible', 'off', 'Position', [0 0 1500 900], 'Color', 'w', 'Name', name);
sv = @(fig, name) exportgraphics(fig, fullfile(out, [name '.png']), 'Resolution', 90);
tryviz = @(name, f) tryOne(name, f, mk, sv);
tryviz('01_kinematics', @(fig) vizKinematicsDashboard(fig, car.derived, struct()));
tryviz('02_renderDesign', @(fig) vizRenderDesign(axes(fig), car, struct()));
tryviz('03_carScene_1p5g', @(fig) vizCarScene(axes(fig), car, 1.5, 'all'));
tryviz('04_clearance', @(fig) vizClearanceHeatmap(axes(fig), car.geometry.hpFront, car.derived.packagingFront, car.design.travelDesign_mm));
tryviz('05_steerSweep', @(fig) vizSteerSweep(axes(fig), car, struct()));
tryviz('06_trackMap_autocross', @(fig) vizTrackMap(axes(fig), all.autocross.track, all.autocross.res, 'V'));
tryviz('07_telemetry_endurance', @(fig) vizTelemetryStack(fig, all.endurance.res, veh));
tryviz('08_GG', @(fig) vizGGOnEnvelope(axes(fig), all.endurance.res, ggv));
tryviz('09_GGV', @(fig) vizGGVSurface(axes(fig), build_ggv(veh, 0:1:40, true)));
tryviz('10_balance', @(fig) vizBalance(axes(fig), ggv, veh));
tryviz('11_points', @(fig) vizPointsBar(axes(fig), all));
tryviz('12_powertrain', @(fig) vizPowertrain(fig, veh));
tryviz('13_tires', @(fig) vizTires(fig, car.tires));
tryviz('14_massLayout', @(fig) vizMassLayout(axes(fig), car));
tryviz('15_aero', @(fig) vizAeroBalance(fig, car, struct()));
mmd = yawMomentDiagram(car, 15); tryviz('16_yawMoment', @(fig) vizYawMomentDiagram(axes(fig), mmd));
st = maneuverStepSteer(car, 15, 0.8, struct()); tryviz('17_stepSteer', @(fig) vizManeuver(fig, st, 'step'));
[res, tBase] = carSensitivity(car, {'mass.cgHeight_m', 'aero.CL', 'tires.pDy1', 'setup.arbFront_NmPerDeg', 'mass.frontFraction'}, 'Autocross', struct());
tryviz('18_tornado', @(fig) vizTornado(axes(fig), res, tBase, 'Autocross'));
fprintf('frames in %s\n', out); disp('DONE');
function tryOne(name, f, mk, sv)
try
    fig = mk(name); f(fig); drawnow; sv(fig, name); close(fig); fprintf('OK   %s\n', name);
catch e
    fprintf('FAIL %s: %s\n', name, e.message); close(findobj('Type', 'figure', 'Name', name));
end
end
