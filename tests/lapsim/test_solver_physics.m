function tests = test_solver_physics
%TEST_SOLVER_PHYSICS Regression tests for the 2026-09-24 solver code review
% fixes (yaw-balanced lateral limit, bisection longitudinal kernel,
% load conservation, brake hardware split, accel staging, skidpad radius,
% endurance penalties, energy-based efficiency, box-constrained racing
% line, vectorized engine thrust). Run from the project root:
%   setup; results = runtests('tests');
tests = functiontests(localfunctions);
end

function [veh, ggv] = fixture()
% one vehicle + envelope shared by every test (the GGV build is the slow part)
persistent V G
if isempty(V)
    setup();
    V = build_vehicle();
    G = build_ggv(V, 0:0.5:45);
end
veh = V; ggv = G;
end

function testLateralLimitIsYawBalanced(testCase)
% at ay_max the LIMITING axle is exactly saturated and the other has slack:
% each axle carries m*ay*(its weight share), by yaw-moment equilibrium
[veh, ~] = fixture();
V = [5 15 30];
[ay, d] = solve_ay_limit(veh, V);
m = veh.mass_total; w = veh.weight_dist_front;
slackF = d.Fy_front_cap ./ (m * ay * w);
slackR = d.Fy_rear_cap  ./ (m * ay * (1 - w));
verifyEqual(testCase, min(slackF, slackR), ones(size(V)), 'AbsTol', 1e-6);
verifyGreaterThanOrEqual(testCase, max(slackF, slackR), ones(size(V)) - 1e-9);
% and it is never above the unbalanced "sum of all four peaks" answer
verifyLessThanOrEqual(testCase, ay .* m, d.Fy_front_cap + d.Fy_rear_cap + 1e-6);
end

function testSurfaceMatchesEnvelopeAtZeroLateral(testCase)
[~, ggv] = fixture();
verifyEqual(testCase, ggv.surface.ax_accel(:, 1)', ggv.ax_accel_max, 'AbsTol', 1e-12);
verifyEqual(testCase, ggv.surface.ax_brake(:, 1)', -ggv.ax_brake_max, 'AbsTol', 1e-12);
verifyEqual(testCase, ggv.surface.ay_max_pure, ggv.ay_max, 'AbsTol', 1e-12);
end

function testLongitudinalLimitsAreMonotoneInLateral(testCase)
% more lateral demand can only leave less longitudinal grip
[~, ggv] = fixture();
verifyTrue(testCase, all(all(diff(ggv.surface.ax_brake, 1, 2) <= 1e-9)));
verifyTrue(testCase, all(all(diff(ggv.surface.ax_accel, 1, 2) <= 1e-9)));
end

function testBrakingLimitIsBinding(testCase)
% at the solved deceleration (ay = 0) one axle is exactly at its limit
% under the fixed bias: recompute both axles' demand/capacity independently
[veh, ~] = fixture();
m = veh.mass_total; r = veh.wheel_radius;
for V = [5 20 35]
    [~, b, d] = solve_ax_limits(veh, V, 0);
    [Fdn, Fdr] = aero_forces(V, veh.aero, -b);
    Ft = m * b - Fdr - veh.rolling_resistance_coeff * (m * 9.81 + Fdn);
    [FL, FR, RL, RR] = four_corner_loads(veh, -b, 0, Fdn);
    [~, xFL] = tire_peak_forces(FL, veh.tire);
    [~, xFR] = tire_peak_forces(FR, veh.tire);
    [~, xRL] = tire_peak_forces(RL, veh.tire);
    [~, xRR] = tire_peak_forces(RR, veh.tire);
    hw = d.brake_hw_axle_force_N - 2 * veh.wheel_inertia_kgm2 / r^2 * b;
    use = [veh.brake_bias_front * Ft / min(xFL + xFR, hw(1)), ...
           (1 - veh.brake_bias_front) * Ft / min(xRL + xRR, hw(2))];
    verifyEqual(testCase, max(use), 1, 'AbsTol', 1e-6);
    verifyEqual(testCase, d.brake_front_binding, use(1) >= use(2));
end
end

function testFourCornerLoadsConserveLoadWithWheelLift(testCase)
[veh, ~] = fixture();
Fd = 800; ay = [-60 -5 0 5 60]; ax = [-40 -3 0 3 40];
[FL, FR, RL, RR] = four_corner_loads(veh, ax, ay, Fd);
total = veh.mass_total * 9.81 + Fd;
verifyEqual(testCase, FL + FR + RL + RR, total * ones(size(ay)), 'RelTol', 1e-12);
verifyGreaterThanOrEqual(testCase, min([FL FR RL RR]), -1e-9);
end

function testBrakeBalanceBarSplitsRodForce(testCase)
[veh, ~] = fixture();
veh.brake_MC_layout = 'tandem';
[FtF, FtR] = brake_torque_capacity(veh);
veh.brake_MC_layout = 'balance_bar'; veh.brake_balance_bar_front = 0.6;
[FbF, FbR] = brake_torque_capacity(veh);
verifyEqual(testCase, FtF, FtR, 'RelTol', 1e-12);                 % identical hardware
verifyEqual(testCase, FbF + FbR, FtF, 'RelTol', 1e-12);           % bar splits one rod force
verifyEqual(testCase, FbF / (FbF + FbR), 0.6, 'AbsTol', 1e-12);   % hydraulic bias = bar split
end

function testWheelForceVectorMatchesScalar(testCase)
[veh, ~] = fixture();
V = [0 3 8 15 25 40 60];
[F, rpm, gear, slip] = wheel_force_at_speed(V, veh.engine, veh.driveline, veh.wheel_radius);
for k = 1:numel(V)
    [f1, r1, g1, s1] = wheel_force_at_speed(V(k), veh.engine, veh.driveline, veh.wheel_radius);
    verifyEqual(testCase, [f1 r1 g1 double(s1)], [F(k) rpm(k) gear(k) double(slip(k))], 'AbsTol', 1e-9);
end
verifyTrue(testCase, slip(1));                 % standing start uses the launch clutch
verifyEqual(testCase, gear(end), veh.driveline.n_gears);
end

function testAccelTimingStartsAtTheLine(testCase)
% D.9.2.3: staged 0.30 m behind the line, timing from the line
[veh, ggv] = fixture();
tr = tracks_fsae(1.0, veh);
verifyEqual(testCase, tr.accel.length, 75.30, 'AbsTol', 1e-9);
verifyEqual(testCase, tr.accel.timing_start_s, 0.30);
res = lap_sim(tr.accel, veh, ggv);
verifyEqual(testCase, res.lap_time, res.t(end) - interp1(res.s, res.t, 0.30), 'AbsTol', 1e-12);
verifyGreaterThan(testCase, interp1(res.s, res.V, 0.30), 1.0);   % already rolling at the line
end

function testSkidpadPathHugsInnerCircle(testCase)
[veh, ~] = fixture();
tr = tracks_fsae(1.0, veh);
verifyEqual(testCase, tr.skidpad_radius, 15.25/2 + veh.overall_width_m/2 + 0.05, 'AbsTol', 1e-12);
verifyLessThan(testCase, tr.skidpad_radius + veh.overall_width_m/2, 21.25/2);   % inside the lane
end

function testEndurancePenaltiesApplyToTotalTime(testCase)
res.lap_time = 60;
out = points_endurance(res, 20, 20, struct('Tmin', 1150, 'DOO', 2, 'OC', 1));
verifyEqual(testCase, out.T_raw, 1200);
verifyEqual(testCase, out.T_corrected, 1200 + 4 + 20);
verifyEqual(testCase, out.Tmax, 1.45 * 1150);
end

function testEfficiencyPaysDragAtConstantSpeed(testCase)
% a constant-speed lap still burns fuel (drag + rolling resistance)
[veh, ~] = fixture();
N = 200; V = 15;
res.V = V * ones(1, N); res.ax = zeros(1, N); res.gear = 3 * ones(1, N);
res.dt = (400 / N / V) * ones(1, N); res.length = 400; res.lap_time = 400 / V;
eff = efficiency_model(res, veh, 1);
[Fdn, Fdr] = aero_forces(V, veh.aero);
E = (Fdr + veh.rolling_resistance_coeff * (veh.mass_total * 9.81 + Fdn)) * 400 / veh.driveline.driveline_efficiency;
verifyEqual(testCase, eff.E_crank_kJ_per_lap, E / 1000, 'RelTol', 1e-9);
verifyTrue(testCase, eff.eligible_fuel);
end

function testRacingLineIsFeasibleOptimalAndFaster(testCase)
[veh, ggv] = fixture();
track = generateRuleTrack('endurance', struct('seed', 101));
[to, info] = optimize_racing_line(track, veh);
verifyTrue(testCase, info.qp_converged);
verifyLessThan(testCase, info.kkt_residual, 1e-8);
verifyLessThanOrEqual(testCase, info.max_offset_m, info.n_max_m + 1e-9);
verifyLessThan(testCase, info.J_after, info.J_before);
rc = lap_sim(track, veh, ggv, 3);
ro = lap_sim(to, veh, ggv, 3);
verifyLessThan(testCase, ro.lap_time, rc.lap_time);
end

function testRacingLineIsNotRidgeDriven(testCase)
% the answer must not depend on the tie-breaker weight once it is small
[veh, ~] = fixture();
track = generateRuleTrack('endurance', struct('seed', 101));
[~, i1] = optimize_racing_line(track, veh, struct('ridge_weight', 1e-8));
[~, i2] = optimize_racing_line(track, veh, struct('ridge_weight', 1e-10));
verifyEqual(testCase, i1.J_after, i2.J_after, 'RelTol', 1e-3);
end

function testLateralTransferReactsFullRollMoment(testCase)
% sum over axles of (outer - inner)/2 * track = m*ay*h (Milliken): the
% tyres react the WHOLE roll moment (review R1-L1 -- it used to be half)
[veh, ~] = fixture();
ay = [2 8 14];
[FL, FR, RL, RR] = four_corner_loads(veh, 0, ay, 0);
M = (FR - FL)/2 * veh.track_front + (RR - RL)/2 * veh.track_rear;
verifyEqual(testCase, M, veh.mass_total * ay * veh.cg_height, 'RelTol', 1e-12);
end

function testWheelLiftPassesMomentToOtherAxle(testCase)
% a front-heavy transfer split that lifts the inside front wheel: the
% moment balance still holds and the excess goes to the rear
[veh, ~] = fixture();
veh.LLTD_front = 0.95;  ay = 17;
[FL, FR, RL, RR, ~, ~, over] = four_corner_loads(veh, 0, ay, 0);
verifyEqual(testCase, FL, 0, 'AbsTol', 1e-9);                   % inside front unloaded
M = (FR - FL)/2 * veh.track_front + (RR - RL)/2 * veh.track_rear;
verifyEqual(testCase, M, veh.mass_total * ay * veh.cg_height, 'RelTol', 1e-12);
verifyFalse(testCase, over);
[~, ~, ~, ~, ~, ~, over2] = four_corner_loads(veh, 0, 40, 0);  % ~4 g: past t/2h
verifyTrue(testCase, over2);
end

function testTotalLLTDIsReported(testCase)
[veh, ggv] = fixture();
verifyGreaterThan(testCase, ggv.LLTD_total_front, 0);
verifyLessThan(testCase, ggv.LLTD_total_front, 1);
% with roll centres at ground the transfer is all elastic, so the total
% front share (in load terms) follows from LLTD_front and the two tracks
% (and, since the suite merge, with no unsprung mass - the unsprung term
% of the three-term split is a third path that ignores LLTD_front)
v0 = veh; v0.roll_center_height_front_m = 0; v0.roll_center_height_rear_m = 0;
v0.unsprung_mass_per_corner = 0;
v0.kin.useRollCurves = false;                % scalar roll-centre fields, not the kinematic curves
g0 = build_ggv(v0, 0:5:10, false);
eF = veh.LLTD_front / veh.track_front;  eR = (1 - veh.LLTD_front) / veh.track_rear;
verifyEqual(testCase, g0.LLTD_total_front, eF / (eF + eR), 'AbsTol', 1e-12);
end

function testEqualLinePressureLimitsCorneringBraking(testCase)
% with lateral load transfer the inside wheel locks first: braking at
% half the lateral limit must be below the pure-braking value
[~, ggv] = fixture();
k = find(ggv.V >= 15, 1);
verifyLessThan(testCase, ggv.surface.ax_brake(k, 11), ggv.surface.ax_brake(k, 1));
end

function testScoresNeverExceedEventMaximum(testCase)
res.lap_time = 3.5;
out = points_acceleration(res, struct('Tmin', 4.0));   % faster than the "field best"
verifyEqual(testCase, out.Score, 100, 'AbsTol', 1e-12);
verifyEqual(testCase, out.Tmin, 3.5);
res.lap_time = 4.2;
out = points_skidpad(res, struct('Tmin', 4.9));
verifyEqual(testCase, out.Score, 75, 'AbsTol', 1e-12);
out = points_acceleration(struct('lap_time', 10), struct('Tmin', 4.0));  % slower than Tmax
verifyEqual(testCase, out.Score, 4.5, 'AbsTol', 1e-12);
end

function testRevLimiterStopsThrust(testCase)
[veh, ~] = fixture();
dl = veh.driveline;
Vred = veh.engine.redline_rpm * 2*pi/60 * veh.wheel_radius / gear_total_ratio(dl.n_gears, dl);
F = wheel_force_at_speed([0.99 1.01] * Vred, veh.engine, dl, veh.wheel_radius);
verifyGreaterThan(testCase, F(1), 0);
verifyEqual(testCase, F(2), 0);
end

function testOpenTracksReachTheFinishLine(testCase)
[veh, ~] = fixture();
tr = tracks_fsae(1.0, veh);
verifyEqual(testCase, tr.accel.s(end), 75.30, 'AbsTol', 1e-9);   % 75 m timed after 0.30 m staging
verifyEqual(testCase, tr.autocross_example.s(end), tr.autocross_example.length, 'AbsTol', 1e-9);
verifyFalse(testCase, tr.autocross_example.closed);
verifyTrue(testCase, tr.autocross_loop.closed);
verifyEqual(testCase, tr.autocross_example.length - tr.autocross_example.timing_start_s, tr.autocross_loop.length, 'AbsTol', 1e-9);
end

function testEfficiencyScoreGatedByEligibility(testCase)
[veh, ~] = fixture();
N = 200; V = 15;
res.V = V * ones(1, N); res.ax = zeros(1, N); res.gear = 3 * ones(1, N);
res.dt = (400 / N / V) * ones(1, N); res.length = 400; res.lap_time = 400 / V;
bench = struct('Tmin', 10 * 20, 'LapTotal_Tmin', 20, 'CO2min', 0.01 * 20, 'LapTotal_CO2min', 20, 'EfficiencyFactor_max', 1.0);
eff = efficiency_model(res, veh, 20, bench);            % 26.7 s/lap vs 10 s best: > 1.45x
verifyFalse(testCase, eff.eligible_time);
verifyEqual(testCase, eff.Score, 0);
end

function testSuspensionExportImport(testCase)
% the Suspension Sim hand-off CSV maps onto build_vehicle overrides
f = [tempname '_summary.csv'];
fid = fopen(f, 'w');
fprintf(fid, 'LLTD_front,wheelbase_m,track_front_m,track_rear_m,roll_center_height_front_m,roll_center_height_rear_m,springRateFront_lbin\n');
fprintf(fid, '0.4631,1.520,1.200,1.180,0.0378,0.0483,250.1\n');
fclose(fid);
[args, pkg] = import_susp_sim_export(f);
delete(f);
veh = build_vehicle(args{:});
verifyEqual(testCase, veh.LLTD_front, 0.4631);
verifyEqual(testCase, veh.track_rear, 1.180);
verifyEqual(testCase, veh.overall_width_m, 1.200 + veh.overall_width_allowance_m, 'AbsTol', 1e-12);
verifyEqual(testCase, pkg.springRateFront_lbin, 250.1);
% an export that flags its damper installation invalid: geometry and roll
% camber come across, the stiffness-derived LLTD does not
f = [tempname '_summary.csv'];
fid = fopen(f, 'w');
fprintf(fid, 'LLTD_front,wheelbase_m,track_front_m,track_rear_m,roll_center_height_front_m,roll_center_height_rear_m,roll_camber_coeff_front,roll_camber_coeff_rear,roll_gradient_deg_per_g,motionRatioValid\n');
fprintf(fid, '0.4631,1.520,1.200,1.180,0.0378,0.0483,0.648,0.598,2.6,0\n');
fclose(fid);
args2 = import_susp_sim_export(f);
delete(f);
names = args2(1:2:end);
verifyTrue(testCase, any(strcmp(names, 'roll_camber_coeff_front')));
verifyFalse(testCase, any(strcmp(names, 'LLTD_front')));
verifyFalse(testCase, any(strcmp(names, 'roll_gradient_deg_per_g')));
end

function testLapTimeIsMeshIndependent(testCase)
% R2-L1: with the adjacent-curvature apex limit, halving the mesh moves a
% corner-heavy lap by far less than the old first-order ~0.2%/m error
[veh, ggv] = fixture();
segs = { {'straight', 40}, {'corner', 10, 180}, {'straight', 40}, {'corner', 10, 180} };
t = zeros(1, 2);
for k = 1:2
    meshes = [1.0 0.5];
    tr = build_track(segs, meshes(k), true);
    r = lap_sim(tr, veh, ggv, 3);
    t(k) = r.lap_time;
end
verifyLessThan(testCase, abs(t(1) - t(2)) / t(2), 5e-4);
end

function testEfficiencyBenchUsesTotalEnduranceTime(testCase)
% R2-L2: bench.Tmin is the fastest team's TOTAL Endurance time
[veh, ~] = fixture();
N = 100; V = 15;
res.V = V * ones(1, N); res.ax = zeros(1, N); res.gear = 3 * ones(1, N);
res.dt = (1000 / N / V) * ones(1, N); res.length = 1000; res.lap_time = 1000 / V;   % 66.7 s laps
bench = struct('Tmin', 22 * 60, 'LapTotal_Tmin', 22, 'CO2min', 0.2 * 22, 'LapTotal_CO2min', 22, 'EfficiencyFactor_max', 1.0);
eff = efficiency_model(res, veh, 22, bench);              % 66.7 s vs 60 s best: eligible (< 1.45x)
verifyTrue(testCase, eff.eligible_time);
verifyGreaterThanOrEqual(testCase, eff.Score, 0);
verifyLessThanOrEqual(testCase, eff.Score, 100);
end

function testBuildVehicleRejectsDerivedAndFlagsUnknown(testCase)
fixture();
verifyError(testCase, @() build_vehicle('mass_total', 300), 'build_vehicle:derivedField');
verifyWarning(testCase, @() build_vehicle('LLTD_Front', 0.6), 'build_vehicle:unknownField');
end

function testTorqueCacheMatchesDirectEvaluation(testCase)
[veh, ~] = fixture();
e1 = veh.engine;  e2 = e1;  e2.restrictor_d_mm = 19.0;
r = [3000 7777 11111 14000];
for pass = 1:2                                     % alternate two engines
    verifyEqual(testCase, engine_torque_cached(r, e1), engine_torque_restricted(r, e1), 'RelTol', 1e-3);
    verifyEqual(testCase, engine_torque_cached(r, e2), engine_torque_restricted(r, e2), 'RelTol', 1e-3);
end
e3 = e1; e3.launch_rpm = e1.launch_rpm + 500;      % not torque-relevant: same table
verifyEqual(testCase, engine_torque_cached(r, e3), engine_torque_cached(r, e1));
end

function testOpenGpsImportKeepsFinish(testCase)
% R2-L5: an open (point-to-point) GPS trace keeps its last segment
fixture();
lat0 = 42.0; lon0 = -83.0;
n = 201; dist = linspace(0, 200, n);                 % 200 m due north
lat = lat0 + dist / 111320;  lon = lon0 * ones(1, n);
tr = import_gps_track([lon(:) lat(:)], struct('close_loop', false, 'width_m', 4));
verifyFalse(testCase, tr.closed);
verifyEqual(testCase, tr.length, 200, 'RelTol', 5e-3);
verifyEqual(testCase, tr.s(end), tr.length, 'AbsTol', 1e-9);
end

function testEventRunnerMatchesDirectPipeline(testCase)
% lapsim/runEvent.m (the one pipeline the app, examples and tests share)
% must reproduce a hand-assembled build_vehicle -> build_ggv -> lap_sim run
[veh, ggv] = fixture();
out = runEvent(carDefault(), 'Skidpad', struct('bench', struct('Tmin', 4.5)));
tr = tracks_fsae(1.0, veh);
res = lap_sim(tr.skidpad, veh, build_ggv(veh, 0:0.25:45));
verifyEqual(testCase, out.res.lap_time, res.lap_time, 'RelTol', 1e-9);
verifyLessThanOrEqual(testCase, out.pts.Score, 75);
verifyGreaterThan(testCase, ggv.ay_max(1), 0);
end

function testSensitivitySweepRanksAndSigns(testCase)
fixture();
tr = build_track({ {'straight', 30}, {'corner', 12, 180}, {'straight', 30}, {'corner', 12, 180} }, 1.0, true);
params = struct('name', {'Car mass', 'Tyre pDy1'}, 'field', {'mass_car', 'tire.pDy1'}, ...
                'delta_frac', {0.1, 0.05});
[r, tb] = sensitivity_sweep(tr, params, struct('verbose', false, 'V_grid', 0:0.5:45));
verifyGreaterThan(testCase, tb, 0);
verifyGreaterThanOrEqual(testCase, r(1).impact, r(2).impact);           % sorted by impact
m = r(strcmp({r.field}, 'mass_car'));  mu = r(strcmp({r.field}, 'tire.pDy1'));
verifyGreaterThan(testCase, m.dt_high, 0);                               % heavier -> slower
verifyLessThan(testCase, mu.dt_high, 0);                                 % grippier -> faster
end

function testGpsImportRecoversNoisyCircle(testCase)
% R3-L1: 1 m GPS noise at 1 m spacing on a 60 m circle -> lap time and
% length within a few % of the truth (the old import was +65%..+400%)
[veh, ggv] = fixture();
R = 60; lat0 = 42; lon0 = -83; rE = 6371000;
rngSaved = rng;  rngCleanup = onCleanup(@() rng(rngSaved));
rng(7, 'twister');   % NOT randn('seed',..): that switches MATLAB to the legacy generator
th = 0:1/R:2*pi*1.02;
x = R*cos(th) + 1.0*randn(size(th));  y = R*sin(th) + 1.0*randn(size(th));
ll = [lon0 + rad2deg(x(:)/(rE*cosd(lat0))), lat0 + rad2deg(y(:)/rE)];
tr = import_gps_track(ll, struct('verbose', false, 'width_m', 4));
truth = lap_sim(build_track({ {'corner', R, 360} }, 1.0, true), veh, ggv);
r = lap_sim(tr, veh, ggv);
verifyEqual(testCase, tr.length, 2*pi*R, 'RelTol', 0.01);
verifyEqual(testCase, r.lap_time, truth.lap_time, 'RelTol', 0.03);
end

function testProceduralTrackIsMeshIndependent(testCase)
% R3-L2: piecewise-exact arc curvature -> lap time barely moves with the mesh
% (16 Oct 2026: on the rule-feature generator, the spline one is retired)
[veh, ggv] = fixture();
t = zeros(1, 2); meshes = [1.0 0.25];
for k = 1:2
    tr = generateRuleTrack('endurance', struct('seed', 101, 'ds_mesh', meshes(k)));
    r = lap_sim(tr, veh, ggv, 3);  t(k) = r.lap_time;
end
verifyLessThan(testCase, abs(t(1) - t(2)) / t(2), 3e-3);
end

function testCurvatureTransitionsKeepHeadingAndCreateCombinedPhases(testCase)
% R3-L3: ramps keep every segment's heading change, and the car now brakes
% and accelerates while cornering on the event layouts
[veh, ggv] = fixture();
segs = { {'straight', 30}, {'corner', 10, 90}, {'straight', 30}, {'corner', -8, 120} };
a = build_track(segs, 0.25, false, 0);
b = build_track(segs, 0.25, false, 3.0);
verifyEqual(testCase, sum(b.kappa .* b.ds), sum(a.kappa .* a.ds), 'AbsTol', 1e-5);   % midpoint sampling of the ramps
tr = tracks_fsae(1.0, veh);
r = lap_sim(tr.autocross_example, veh, ggv);
verifyGreaterThan(testCase, sum(abs(r.long_g) > 0.2 & abs(r.lat_g) > 0.3), 20);
end

function testCamberHelpsOuterHurtsInnerWheel(testCase)
% R3-L8: negative static camber leans the OUTSIDE tyre into the turn and
% the INSIDE one away from it; body roll tilts both out of the turn
[veh, ~] = fixture();
veh.kin.useRollCurves = false;               % exercise the scalar (roll gradient x roll camber) path
veh.roll_gradient_deg_per_g = 0;
[cFL, cFR] = camber_toward_turn(veh, 5);             % ay > 0: right wheels outside
verifyEqual(testCase, cFR, -veh.static_camber_front_deg, 'AbsTol', 1e-12);
verifyEqual(testCase, cFL,  veh.static_camber_front_deg, 'AbsTol', 1e-12);
[cFLn, cFRn] = camber_toward_turn(veh, -5);          % mirror image turn
verifyEqual(testCase, [cFLn cFRn], [cFR cFL], 'AbsTol', 1e-12);
veh.roll_gradient_deg_per_g = 1.0;
[cFL2, cFR2] = camber_toward_turn(veh, 9.81);        % 1 g -> 1 deg roll
verifyEqual(testCase, cFR2, cFR - veh.roll_camber_coeff_front, 'AbsTol', 1e-12);
verifyEqual(testCase, cFL2, cFL - veh.roll_camber_coeff_front, 'AbsTol', 1e-12);
end

function testCoastDownAboveTerminalSpeed(testCase)
% R3-L5: past the rev limiter the car can only coast (negative limit)
[veh, ~] = fixture();
dl = veh.driveline;
Vred = veh.engine.redline_rpm * 2*pi/60 * veh.wheel_radius / gear_total_ratio(dl.n_gears, dl);
ax = solve_ax_limits(veh, 1.02 * Vred, 0);
verifyLessThan(testCase, ax, 0);
end
