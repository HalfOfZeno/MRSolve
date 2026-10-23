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
