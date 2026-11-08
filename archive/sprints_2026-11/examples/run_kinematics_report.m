%% RUN_KINEMATICS_REPORT  Command-line kinematics report for the current car
% (the app's Suspension page, as text + figures). Uses the same functions.
setup();
car = carDerive(carDefault(), 'full');
d = car.derived;
fprintf('\n=== FSAE_SimSuite kinematics report: %s ===\n', car.meta.hardpointSet);
fprintf('Wheelbase %.0f mm, track F/R %.0f/%.0f mm\n', 1000*car.geometry.wheelbase_m, 1000*car.geometry.trackFront_m, 1000*car.geometry.trackRear_m);
fprintf('%-38s %10s %10s\n', '', 'front', 'rear');
rows = {'Motion ratio at ride', d.motionRatioFront, d.motionRatioRear; 'Wheel rate [N/mm]', d.wheelRateFront_Npmm, d.wheelRateRear_Npmm; ...
    'Roll stiffness [N m/deg]', d.KphiFront_NmPerDeg, d.KphiRear_NmPerDeg; 'Ride frequency [Hz]', d.rideFreqFront_Hz, d.rideFreqRear_Hz; ...
    'RC height at ride [mm]', 1000*d.rcHeightFront_m, 1000*d.rcHeightRear_m; 'Roll-camber coeff [deg/deg]', d.rollCamberCoeffFront, d.rollCamberCoeffRear; ...
    'Usable travel [mm]', d.usableTravelFront_mm, d.usableTravelRear_mm; 'Link-tyre clearance [mm]', d.packagingFront.minClearanceMm, d.packagingRear.minClearanceMm};
for k = 1:size(rows, 1), fprintf('%-38s %10.3f %10.3f\n', rows{k, :}); end
fprintf('Front roll-stiffness share %.1f %%, roll gradient %.2f deg/g, max outer steer %.1f deg\n', 100*d.LLTD_front, d.rollGradient_degPerG, d.maxSteerOuter_deg);
printRules(checkRules(car));
f = figure('Position', [50 50 1500 800]); vizKinematicsDashboard(f, d);
f2 = figure('Position', [50 50 1200 450]); t = tiledlayout(f2, 1, 2); [hpF, hpR] = carHardpoints(car);
vizClearanceHeatmap(nexttile(t), hpF, d.packagingFront, [-d.strokeFront.usableDroopMm d.strokeFront.usableBumpMm]);
vizClearanceHeatmap(nexttile(t), hpR, d.packagingRear, [-d.strokeRear.usableDroopMm d.strokeRear.usableBumpMm]);
