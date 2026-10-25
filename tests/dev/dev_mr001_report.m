% dev_mr001_report (25 Oct 2026): data + figures for the MR001 design report.
% Compares the generic SEED geometry (same inputs) with the DESIGNED MR001 geometry
% (run 3 front + run 2 rear) and the v6 reference; writes PNGs to reports/MR001/figs.
warning('off', 'all'); set(0, 'DefaultFigureVisible', 'off');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR001'); figs = fullfile(out, 'figs'); if ~isfolder(figs), mkdir(figs); end
car = carMR001();
seed = car; [seed.geometry.hpFront, seed.geometry.hpRear] = mr001Seed(car); seed.meta.hardpointSet = 'MR001 generic seed';
if isfield(seed, 'derived'), seed = rmfield(seed, 'derived'); end
v6 = carDefault();
C = {seed, car, v6}; names = {'seed', 'MR001', 'v6'};
R = struct();
for k = 1:3
    c = carDerive(C{k}, 'standard', true); d = c.derived;
    R.(names{k}).car = c;
    R.(names{k}).kin = struct('rcF', d.rcHeightFront_m*1000, 'rcR', d.rcHeightRear_m*1000, 'rollCamF', d.rollCamberCoeffFront, 'rollCamR', d.rollCamberCoeffRear, ...
        'rollSteerF', d.rollSteerFront_degPerDeg, 'rollSteerR', d.rollSteerRear_degPerDeg, 'MRF', d.motionRatioFront, 'MRR', d.motionRatioRear, ...
        'fF', d.rideFreqFront_Hz, 'fR', d.rideFreqRear_Hz, 'travF', d.usableTravelFront_mm, 'travR', d.usableTravelRear_mm, ...
        'antiDive', d.antiDiveFront_pct, 'antiSquat', d.antiSquatRear_pct, 'LLTD', d.LLTD_front, 'rollGrad', d.rollGradient_degPerG, ...
        'steerOuter', d.maxSteerOuter_deg, 'KphiF', d.KphiFront_NmPerDeg, 'KphiR', d.KphiRear_NmPerDeg);
    r = checkRules(c); R.(names{k}).rulesPass = r.allPass; R.(names{k}).rulesFailed = r.nFailed;
    a = runAllEvents(c); R.(names{k}).events = a.summary; R.(names{k}).a = a;
    [cF, cR] = carCompliance(c); R.(names{k}).compl = [cF.toePerFy cF.camberPerFy cR.toePerFy cR.camberPerFy] * 1000;
    fprintf('%-6s rules %d  accel %.3f skid %.3f ax %.2f end %.2f | RC %.1f/%.1f rollCam %.2f/%.2f bump %s f %.2f/%.2f travel %.0f/%.0f LLTD %.3f\n', names{k}, r.allPass, ...
        a.summary.accel_s, a.summary.skidpad_s, a.summary.autocross_s, a.summary.endurance_lap_s, R.(names{k}).kin.rcF, R.(names{k}).kin.rcR, ...
        R.(names{k}).kin.rollCamF, R.(names{k}).kin.rollCamR, '-', R.(names{k}).kin.fF, R.(names{k}).kin.fR, R.(names{k}).kin.travF, R.(names{k}).kin.travR, R.(names{k}).kin.LLTD);
end
% ---- figures ----
col = lines(3);
% 1 kinematics: camber and toe vs wheel travel, seed vs MR001, both axles
f = figure('Position', [0 0 1100 700]); t = tiledlayout(f, 2, 2, 'Padding', 'compact');
ax1 = nexttile(t); ax2 = nexttile(t); ax3 = nexttile(t); ax4 = nexttile(t);
for k = 1:2
    d = R.(names{k}).car.derived; sF = d.sweepFront; sR = d.sweepRear;
    plot(ax1, sF.wheelTravel, sF.camberDeg, 'Color', col(k,:), 'LineWidth', 1.5, 'DisplayName', names{k}); hold(ax1, 'on');
    plot(ax2, sF.wheelTravel, sF.toeDeg, 'Color', col(k,:), 'LineWidth', 1.5, 'DisplayName', names{k}); hold(ax2, 'on');
    plot(ax3, sR.wheelTravel, sR.camberDeg, 'Color', col(k,:), 'LineWidth', 1.5, 'DisplayName', names{k}); hold(ax3, 'on');
    plot(ax4, sR.wheelTravel, sR.toeDeg, 'Color', col(k,:), 'LineWidth', 1.5, 'DisplayName', names{k}); hold(ax4, 'on');
end
title(ax1, 'Front camber vs wheel travel'); title(ax2, 'Front toe vs wheel travel (bump steer)'); title(ax3, 'Rear camber vs wheel travel'); title(ax4, 'Rear toe vs wheel travel');
for ax = [ax1 ax2 ax3 ax4], xlabel(ax, 'wheel travel, mm (+ bump)'); grid(ax, 'on'); legend(ax, 'Location', 'best'); xlim(ax, [-30 30]); end
ylabel(ax1, 'camber, deg'); ylabel(ax2, 'toe, deg (+ out)'); ylabel(ax3, 'camber, deg'); ylabel(ax4, 'toe, deg');
exportgraphics(f, fullfile(figs, 'kinematics_seed_vs_mr001.png'), 'Resolution', 130); close(f);
% 2 kinematics dashboard of the designed car
f = figure('Position', [0 0 1400 700]); vizKinematicsDashboard(f, R.MR001.car.derived); exportgraphics(f, fullfile(figs, 'kinematics_dashboard_mr001.png'), 'Resolution', 110); close(f);
% 3 autocross speed trace seed vs MR001
f = figure('Position', [0 0 1100 420]); ax = axes(f); hold(ax, 'on');
for k = 1:2, res = R.(names{k}).a.autocross.res; plot(ax, res.s, res.V * 3.6, 'Color', col(k,:), 'LineWidth', 1.2, 'DisplayName', sprintf('%s  %.2f s', names{k}, res.lap_time)); end
xlabel(ax, 'distance, m'); ylabel(ax, 'speed, km/h'); title(ax, 'Autocross speed trace: generic seed vs MR001 geometry (same inputs, same setup)'); grid(ax, 'on'); legend(ax, 'Location', 'best');
exportgraphics(f, fullfile(figs, 'autocross_speed_seed_vs_mr001.png'), 'Resolution', 130); close(f);
% 4 telemetry stack MR001 autocross
f = figure('Position', [0 0 1100 900]); vizTelemetryStack(f, R.MR001.a.autocross.res, R.MR001.a.veh); exportgraphics(f, fullfile(figs, 'telemetry_autocross_mr001.png'), 'Resolution', 110); close(f);
% 5 G-G on envelope
f = figure('Position', [0 0 700 600]); ax = axes(f); vizGGOnEnvelope(ax, R.MR001.a.autocross.res, R.MR001.a.ggv); title(ax, 'MR001 autocross: G-G used vs the G-G-V envelope'); exportgraphics(f, fullfile(figs, 'gg_envelope_mr001.png'), 'Resolution', 130); close(f);
% 6 powertrain
f = figure('Position', [0 0 1200 450]); vizPowertrain(f, R.MR001.a.veh); exportgraphics(f, fullfile(figs, 'powertrain_mr001.png'), 'Resolution', 120); close(f);
% 7 dimensions sweep
D = load(fullfile(out, 'MR001_dimensions.mat')); G = D.SD.grid;
f = figure('Position', [0 0 800 420]); ax = axes(f); hold(ax, 'on');
tf = unique(G.trackFront_m);
for i = 1:numel(tf), m = G.trackFront_m == tf(i); plot(ax, G.wheelbase_m(m), G.points(m), '-o', 'LineWidth', 1.4, 'DisplayName', sprintf('track %.2f / %.3f m', tf(i), tf(i)*0.967)); end
xlabel(ax, 'wheelbase, m'); ylabel(ax, 'robust points (3 courses per event)'); title(ax, 'Dimensions sweep: points vary < 1 % across the legal range'); grid(ax, 'on'); legend(ax, 'Location', 'best');
exportgraphics(f, fullfile(figs, 'dimensions_sweep.png'), 'Resolution', 130); close(f);
% 8 aero platform
f = figure('Position', [0 0 1200 450]); try, vizAeroBalance(f, R.MR001.car); exportgraphics(f, fullfile(figs, 'aero_platform_mr001.png'), 'Resolution', 120); catch ME, fprintf('aero fig: %s\n', ME.message); end; close(f);
% 9 corner drawings
try, exportDrawings(R.MR001.car, figs); catch ME, fprintf('drawings: %s\n', ME.message); end
% 10 track map coloured by speed
try, f = figure('Position', [0 0 900 700]); ax = axes(f); vizTrackMap(ax, R.MR001.a.autocross.track, R.MR001.a.autocross.res, 'speed'); title(ax, 'MR001 autocross layout, coloured by speed'); exportgraphics(f, fullfile(figs, 'trackmap_autocross_mr001.png'), 'Resolution', 120); close(f); catch ME, fprintf('trackmap: %s\n', ME.message); end
% 12 tyre prior + uncertainty box
try, f = figure('Position', [0 0 1300 700]); vizTires(f, R.MR001.car.tires); exportgraphics(f, fullfile(figs, 'tyre_prior_mr001.png'), 'Resolution', 110); close(f); catch ME, fprintf('tyres: %s\n', ME.message); end
% 13 chassis stiffness sweep (24 Oct whole-car run) with the handling floor
try
    E = load(fullfile(root, 'reports', 'design_2026-10-24', 'everything_fresh.mat')); Sc = E.R.detail.chassis;
    f = figure('Position', [0 0 800 420]); ax = axes(f); g = Sc.grid; fin = isfinite(g);
    plot(ax, g(fin), Sc.points(fin), '-o', 'LineWidth', 1.5, 'DisplayName', 'robust points (mass charged 4 kg per 1000 N m/deg)'); hold(ax, 'on');
    yl = ylim(ax); plot(ax, 3 * Sc.KphiTotal_NmPerDeg * [1 1], yl, '--', 'LineWidth', 1.2, 'DisplayName', 'handling floor 3 x (Kf + Kr)');
    xlabel(ax, 'chassis torsional stiffness, N m/deg'); ylabel(ax, 'points'); title(ax, 'Torsional stiffness: points alone pick the softest frame - the floor is a handling criterion'); grid(ax, 'on'); legend(ax, 'Location', 'best');
    exportgraphics(f, fullfile(figs, 'chassis_stiffness_sweep.png'), 'Resolution', 130); close(f);
catch ME, fprintf('chassis fig: %s\n', ME.message); end
% 14 aero design sweep
try
    A = load(fullfile(root, 'reports', 'design_2026-10-24', 'aero_design.mat')); Da = A.D;
    f = figure('Position', [0 0 1200 420]); t2 = tiledlayout(f, 1, 2, 'Padding', 'compact');
    ax = nexttile(t2); hold(ax, 'on');
    for i = 1:numel(Da.LD), plot(ax, Da.ClA, Da.points(:, i), '-o', 'LineWidth', 1.3, 'DisplayName', sprintf('L/D %.1f', Da.LD(i))); end
    xline(ax, Da.targetClA, '--', 'T.7 box ~4.6'); xlabel(ax, 'ClA, m^2'); ylabel(ax, 'points'); title(ax, 'Downforce: points vs ClA (knee 5.5, box-limited to 4.6)'); grid(ax, 'on'); legend(ax, 'Location', 'best');
    ax = nexttile(t2); plot(ax, Da.CoP, Da.pointsCoP, '-o', 'LineWidth', 1.3); xline(ax, Da.bestCoP, '--', 'best 0.35'); xline(ax, Da.massBalanceCoP, ':', 'mass balance 0.45');
    xlabel(ax, 'CoP, front share'); ylabel(ax, 'points'); title(ax, 'Centre of pressure: ahead of the mass balance'); grid(ax, 'on');
    exportgraphics(f, fullfile(figs, 'aero_design_sweep.png'), 'Resolution', 130); close(f);
catch ME, fprintf('aero sweep fig: %s\n', ME.message); end
% 15 posed CAD corner sweep frames (kinematics on the stand-in model)
try
    o = cadKinematicSweep(R.MR001.car, 'front', struct('file', fullfile(figs, 'cad_front_sweep_%03d.png'), 'headless', true, 'maxFrames', 8));
catch ME, fprintf('cad sweep: %s\n', ME.message); end
% 16 yaw-moment diagram at 15 m/s
try
    f = figure('Position', [0 0 800 600]); ax = axes(f); mm = yawMomentDiagram(R.MR001.car, 15); vizYawMomentDiagram(ax, mm);
    title(ax, sprintf('MR001 yaw-moment diagram at 15 m/s: K = %.2f deg/g, trimmed limit %.2f g', mm.understeerGradient_degPerG, mm.ayMaxTrim_g));
    exportgraphics(f, fullfile(figs, 'yaw_moment_15mps_mr001.png'), 'Resolution', 130); close(f); R.mmm15 = mm;
catch ME, fprintf('mmm: %s\n', ME.message); end
% 17 Monte Carlo over rule courses: seed vs MR001
try
    mc = monteCarloTracks(R.MR001.car, struct('n', 6, 'compare', struct('name', 'seed', 'car', R.seed.car), 'seed', 2026));
    f = figure('Position', [0 0 1300 800]); vizMonteCarlo(f, mc); exportgraphics(f, fullfile(figs, 'montecarlo_seed_vs_mr001.png'), 'Resolution', 110); close(f); R.mc = mc; disp(mc.summary);
catch ME, fprintf('mc: %s\n', ME.message); end
% 11 aero platform report lines
AP = aeroPlatformReport(R.MR001.car); fprintf('%s\n', AP.lines{:});
S = steeringSystem(R.MR001.car); fprintf('%s\n', S.lines{:});
save(fullfile(out, 'MR001_report_data.mat'), 'R', 'AP', 'S');
disp(R.seed.events); disp(R.MR001.events); disp(R.v6.events);
disp('DONE');
