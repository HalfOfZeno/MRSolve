function tests = test_aeroMap
%TEST_AEROMAP The ride-height aero map (14 Oct 2026): flat by default (the
% constants everywhere, so nothing moves), the example map converges with
% the downforce and gives more downforce as the car squats, the rear-wing
% angle is a linear setup variable, a per-speed centre of pressure flows
% through the load transfer, and the lap sim still runs.
tests = functiontests(localfunctions);
end

function testFlatMapReproducesTheConstants(testCase)
car = carDefault(); veh = build_vehicle(car); ap = veh.aero;
[ClA, CdA, cop] = aeroMap(ap, [10 35 70], [20 45 90]);
verifyEqual(testCase, ClA, ap.CL * ap.A * ones(1, 3), 'AbsTol', 1e-12);
verifyEqual(testCase, CdA, ap.CD * ap.A * ones(1, 3), 'AbsTol', 1e-12);
verifyEqual(testCase, cop, ap.CoP_front_frac * ones(1, 3), 'AbsTol', 1e-12);
V = [10 20 30];
[F1, D1] = aero_forces(V, ap); [F2, D2, h, cop2, info] = aero_converged(veh, V, 0);
verifyEqual(testCase, F2, F1, 'RelTol', 1e-12); verifyEqual(testCase, D2, D1, 'RelTol', 1e-12);
verifyEqual(testCase, cop2, ap.CoP_front_frac * ones(size(V)), 'AbsTol', 1e-12);
verifyLessThan(testCase, h(:, 1), ap.rideHeightFront_mm + 1e-9);                  % the car still squats, the map just does not care
verifyEqual(testCase, info.iterations, 4);
end

function testExampleMapConvergesAndAddsDownforce(testCase)
car = carDefault(); car.aero.map = aeroMapExample(car.aero); veh = build_vehicle(car); ap = veh.aero;
V = [15 30];
[F1] = aero_forces(V, ap);
[F2, ~, h, cop, info] = aero_converged(veh, V, 0);
verifyGreaterThan(testCase, F2(2), F1(2));                                   % lower ride height -> more downforce
verifyLessThan(testCase, info.residual_N, 1);                               % the fixed point has converged
verifyLessThan(testCase, h(2, 1), ap.rideHeightFront_mm);
verifyGreaterThan(testCase, cop(2), ap.CoP_front_frac);                     % CoP moves forward as the nose drops
% travel consistent with the camber model's own formula
[tF, tR] = heave_travel(veh, 0, F2, cop);
verifyEqual(testCase, info.travelF_mm, tF, 'AbsTol', 1e-9); verifyEqual(testCase, info.travelR_mm, tR, 'AbsTol', 1e-9);
end

function testRearWingAngleIsLinear(testCase)
car = carDefault(); ap = car.aero;
[c0, d0, p0] = aeroMap(ap, 35, 45);
ap.rearWing.angle_deg = ap.rearWing.ref_deg + 4;
[c1, d1, p1] = aeroMap(ap, 35, 45);
verifyEqual(testCase, c1 - c0, 4 * ap.rearWing.dClA_per_deg, 'AbsTol', 1e-12);
verifyEqual(testCase, d1 - d0, 4 * ap.rearWing.dCdA_per_deg, 'AbsTol', 1e-12);
verifyEqual(testCase, p1 - p0, 4 * ap.rearWing.dCoP_per_deg, 'AbsTol', 1e-12);
% and aero_forces (no ride heights) sees the wing too
F0 = aero_forces(25, car.aero); F1 = aero_forces(25, ap);
verifyGreaterThan(testCase, F1, F0);
% the transient model reads it as well
car2 = car; car2.aero = ap; veh2 = build_vehicle(car2); M = transientBuildModel(car2, veh2);
verifyEqual(testCase, M.CLA, c1, 'AbsTol', 1e-12);
end

function testVectorCentreOfPressureInTheLoadTransfer(testCase)
car = carDefault(); veh = build_vehicle(car);
Fd = [500 800]; copV = [0.40 0.50];
veh2 = veh; veh2.aero.CoP_front_frac = copV;
[FL, FR, RL, RR, Ff, Fr] = four_corner_loads(veh2, [0 0], [0 0], Fd);
verifyEqual(testCase, Ff, veh.Fz_front_static + Fd .* copV, 'RelTol', 1e-12);
verifyEqual(testCase, FL + FR + RL + RR, Ff + Fr, 'RelTol', 1e-12);
end

function testLapSimRunsWithTheExampleMap(testCase)
car = carDefault(); car.aero.map = aeroMapExample(car.aero);
out = runEvent(car, 'Skidpad', struct('V_grid', 0:1:45));
verifyTrue(testCase, isfinite(out.res.lap_time) && out.res.lap_time > 3 && out.res.lap_time < 6);
verifyTrue(testCase, isfield(out.ggv, 'rideHeight_mm') && all(isfinite(out.ggv.rideHeight_mm(:))));
% flat map: identical to the constants-only path (24 Oct 2026: the tyre prior moved
% the absolute time, so compare the two paths instead of a hard-coded 4.353 s)
out0 = runEvent(carDefault(), 'Skidpad', struct('V_grid', 0:1:45));
carC = carDefault(); carC.aero.map.enabled = false;
outC = runEvent(carC, 'Skidpad', struct('V_grid', 0:1:45));
verifyEqual(testCase, out0.res.lap_time, outC.res.lap_time, 'AbsTol', 1e-6);
end

function testAeroChartDraws(testCase)
fig = figure('Visible', 'off'); testCase.addTeardown(@() close(fig));
H = vizAeroBalance(fig, carDefault());
verifyEqual(testCase, numel(H.ax), 2);
end

function testMapLoaderRoundTripsGridAndScatter(testCase)
% 25 Oct 2026 (gap 6): aeroMapFromTable builds the map from a long table of
% runs - a full grid as is, a scattered set gridded on its hull - and the
% result reproduces the source map where it was sampled.
car = carDefault(); car.aero.map = aeroMapExample(car.aero);
[HR, HF] = meshgrid(car.aero.map.hR_mm(1:2:end), car.aero.map.hF_mm(1:2:end));
T = table(HF(:), HR(:), 'VariableNames', {'hF_mm', 'hR_mm'});
[T.ClA, T.CdA, T.CoP] = aeroMap(car.aero, HF(:), HR(:));
mp = aeroMapFromTable(T, struct('source', 'unit test'));
verifyFalse(testCase, mp.gridded);
verifyEqual(testCase, mp.hF_mm, car.aero.map.hF_mm(1:2:end));
c2 = car; c2.aero.map = mp;
verifyEqual(testCase, aeroMap(c2.aero, 25, 45), aeroMap(car.aero, 25, 45), 'RelTol', 1e-9);   % a grid node
% scattered subset: still a map, hull recorded, close to the source inside the hull
rng(3); T2 = T(randperm(height(T), 25), :);
mp2 = aeroMapFromTable(T2);
verifyTrue(testCase, mp2.gridded); verifyGreaterThanOrEqual(testCase, size(mp2.hull, 1), 3);
c3 = car; c3.aero.map = mp2;
verifyEqual(testCase, aeroMap(c3.aero, 35, 45), aeroMap(car.aero, 35, 45), 'RelTol', 0.05);
% forces at a speed + CL/CD with an area are accepted too
q = 0.5 * 1.225 * 20^2;
T3 = table(T.hF_mm, T.hR_mm, T.ClA * q, T.CdA * q, T.ClA .* T.CoP * q, T.ClA .* (1 - T.CoP) * q, 'VariableNames', {'hF', 'hR', 'Fz_N', 'Fx_N', 'FzFront_N', 'FzRear_N'});
mp3 = aeroMapFromTable(T3, struct('V_mps', 20));
verifyEqual(testCase, mp3.ClA, mp.ClA, 'RelTol', 1e-9); verifyEqual(testCase, mp3.CoP, mp.CoP, 'AbsTol', 1e-9);
verifyError(testCase, @() aeroMapFromTable(table(T.hF_mm, T.hR_mm, T.ClA, 'VariableNames', {'hF', 'hR', 'CL'})), 'aeroMapFromTable:area');
end

function testPlatformReportReadsTheMap(testCase)
% 25 Oct 2026 (gap 6): the platform report - flat map says so and shows no
% CoP shift; the example map shows ground effect (ClA rises with speed),
% forward CoP under braking, a stall margin and a stiffer platform requirement.
car = carDerive(carDefault(), 'quick');
R0 = aeroPlatformReport(car);
verifyTrue(testCase, R0.flat);
verifyEqual(testCase, R0.copBrake, 0, 'AbsTol', 1e-3);          % flat map: no CoP walk (convergence residual only)
verifyEqual(testCase, R0.balanceDrift, 0, 'AbsTol', 1e-3);
verifyGreaterThan(testCase, R0.platform.sagFront_mm, 5);
verifyGreaterThan(testCase, R0.platform.rideFreqRequired_Hz(1), R0.platform.rideFreqNow_Hz(1));
car.aero.map = aeroMapExample(car.aero);
R1 = aeroPlatformReport(car);
verifyFalse(testCase, R1.flat);
verifyGreaterThan(testCase, R1.table.ClA(5), R1.table.ClA(1));          % ground effect with the sag
verifyGreaterThan(testCase, R1.copBrake, 0.005);                         % nose down -> CoP forward
verifyLessThan(testCase, R1.sens.dClA_dhF, 0);                           % lower front = more ClA
verifyTrue(testCase, isfinite(R1.stall.margin_mm));
verifyEqual(testCase, numel(R1.lines), 7);
end
