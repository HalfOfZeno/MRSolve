function tests = test_massModel
%TEST_MASSMODEL The component mass model (14 Oct 2026): the default table
% reproduces the reconciled targets, the derivation is the parallel-axis
% sum it claims to be, the driver row follows car.mass.driver_kg, a direct
% scalar edit switches the model off rather than being overwritten, and
% the vehicle model consumes the derived numbers.
tests = functiontests(localfunctions);
end

function testDefaultsReproduceTheTargets(testCase)
car = carDefault();
verifyTrue(testCase, car.mass.useComponents);
verifyEqual(testCase, car.mass.car_kg, 225, 'AbsTol', 1e-9);
verifyEqual(testCase, car.mass.total_kg, 300, 'AbsTol', 1e-9);
verifyEqual(testCase, car.mass.frontFraction, 0.45, 'AbsTol', 0.01);
verifyEqual(testCase, car.mass.cgHeight_m, 0.260, 'AbsTol', 0.005);
verifyEqual(testCase, car.mass.unsprungPerCorner_kg, 9, 'AbsTol', 1e-9);
verifyTrue(testCase, car.mass.Izz_kgm2 > 70 && car.mass.Izz_kgm2 < 150);
verifyTrue(testCase, car.mass.Ixx_kgm2 > 10 && car.mass.Iyy_kgm2 > 30);
verifyEqual(testCase, car.mass.wheelInertia_kgm2, 0.20, 'AbsTol', 1e-9);
end

function testParallelAxisOnTwoPointMasses(testCase)
car = carDefault();
C = struct('name', {'A', 'B'}, 'mass_kg', {10, 30}, 'x_mm', {0, 1000}, 'y_mm', {0, 0}, 'z_mm', {100, 300}, ...
    'Ixx_kgm2', {0, 0}, 'Iyy_kgm2', {0, 0}, 'Izz_kgm2', {1, 2}, 'sprung', {true, true}, 'corner', {'', ''}, 'tag', {'REAL', 'REAL'});
car.mass.components = C;
P = massProperties(car);
verifyEqual(testCase, P.total_kg, 40); verifyEqual(testCase, P.driver_kg, 0);
verifyEqual(testCase, P.cg_mm, [750 0 250], 'AbsTol', 1e-9);
verifyEqual(testCase, P.Izz_kgm2, 3 + 10 * 0.75^2 + 30 * 0.25^2, 'AbsTol', 1e-9);
verifyEqual(testCase, P.Ixx_kgm2, 10 * 0.15^2 + 30 * 0.05^2, 'AbsTol', 1e-9);
verifyEqual(testCase, P.Iyy_kgm2, 10 * (0.75^2 + 0.15^2) + 30 * (0.25^2 + 0.05^2), 'AbsTol', 1e-9);
verifyTrue(testCase, all(isnan(P.unsprung_kg)));
end

function testDriverRowFollowsDriverMass(testCase)
car = carDefault(); car.mass.driver_kg = 95; car = carRederiveTotals(car);
verifyEqual(testCase, car.mass.total_kg, 320, 'AbsTol', 1e-9);
verifyEqual(testCase, car.mass.car_kg, 225, 'AbsTol', 1e-9);
P = massProperties(car); verifyEqual(testCase, P.driver_kg, 95);
end

function testScalarEditWins(testCase)
car = carDefault();
car = setNested(car, 'mass.cgHeight_m', 0.30); car = carRederiveTotals(car);
verifyFalse(testCase, car.mass.useComponents);
verifyEqual(testCase, car.mass.cgHeight_m, 0.30);
car = carRederiveTotals(car); verifyEqual(testCase, car.mass.cgHeight_m, 0.30);   % stays
% editing the table instead keeps the model live
car2 = carDefault(); car2.mass.components(1).mass_kg = car2.mass.components(1).mass_kg + 10; car2 = carRederiveTotals(car2);
verifyTrue(testCase, car2.mass.useComponents); verifyEqual(testCase, car2.mass.car_kg, 235, 'AbsTol', 1e-9);
end

function testVehicleModelUsesTheDerivedNumbers(testCase)
car = carDefault(); car.mass.components(2).x_mm = car.mass.components(2).x_mm + 200; car = carRederiveTotals(car);
veh = build_vehicle(car);
verifyEqual(testCase, veh.weight_dist_front, car.mass.frontFraction, 'AbsTol', 1e-12);
verifyEqual(testCase, veh.yaw_inertia, car.mass.Izz_kgm2, 'AbsTol', 1e-12);
verifyLessThan(testCase, car.mass.frontFraction, 0.449);                % the engine moved back
end

function testLayoutChartDraws(testCase)
fig = figure('Visible', 'off'); testCase.addTeardown(@() close(fig));
H = vizMassLayout(axes(fig), carDefault());
verifyTrue(testCase, isfield(H, 'props') && H.props.total_kg == 300);
end
