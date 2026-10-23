function tests = test_kinematic_coupling
%TEST_KINEMATIC_COUPLING Phase 2: the lap simulator reads camber-to-ground,
% toe and roll-centre migration from the car's own roll-sweep kinematics.
tests = functiontests(localfunctions);
end

function testRollCurvesExistAndAreSane(testCase)
car = carDerive(carDefault());
rc = car.derived.rollCurves;
verifyEqual(testCase, rc.rollF(1), 0, 'AbsTol', 1e-9);
verifyGreaterThan(testCase, rc.rollF(end), 2.5);                 % covers the roll the car actually sees (~1 deg/g)
verifyEqual(testCase, rc.camberOuterF(1), car.setup.staticCamberFront_deg, 'AbsTol', 1e-6);
verifyEqual(testCase, rc.rcHeightF_mm(1), 1000 * car.derived.rcHeightFront_m, 'AbsTol', 1e-6);
% outer wheel loses negative camber with roll (body roll adds positive camber
% to the ground), inner wheel gains
verifyGreaterThan(testCase, rc.camberOuterF(end), rc.camberOuterF(1));
verifyLessThan(testCase, rc.camberInnerF(end), rc.camberInnerF(1));
verifyTrue(testCase, all(isfinite([rc.rcHeightF_mm rc.rcHeightR_mm rc.toeOuterF rc.toeOuterR])));
end

function testLapSimUsesTheCurves(testCase)
car = carDerive(carDefault());
veh = build_vehicle(car);
verifyTrue(testCase, veh.kin.useRollCurves);
ay = [0 6 12];
[cFL, cFR] = camber_toward_turn(veh, ay);
phi = veh.roll_gradient_deg_per_g * ay / 9.81;
expOuter = -interp1(veh.kin.rollF, veh.kin.camberOuterF, phi);
verifyEqual(testCase, cFR, expOuter, 'AbsTol', 1e-12);           % ay > 0: right wheels outside
verifyEqual(testCase, cFL(1), -cFR(1), 'AbsTol', 1e-12);         % no roll: inner = -outer (toward-turn convention)
% the linear stand-in agrees to within a few hundredths of a degree at 1 g
veh0 = veh; veh0.kin.useRollCurves = false;
[c0L, c0R] = camber_toward_turn(veh0, ay);
verifyEqual(testCase, cFR, c0R, 'AbsTol', 0.15);
verifyEqual(testCase, cFL, c0L, 'AbsTol', 0.15);
% an override of a scalar stand-in switches the curves off
veh1 = build_vehicle(car, 'roll_camber_coeff_front', 0.5);
verifyFalse(testCase, veh1.kin.useRollCurves);
end

function testRollCentreMigrationEntersLoadTransfer(testCase)
car = carDerive(carDefault()); veh = build_vehicle(car);
ay = 15;
[FL1, FR1] = four_corner_loads(veh, 0, ay, 0);
veh0 = veh; veh0.kin.useRollCurves = false;
[FL0, FR0] = four_corner_loads(veh0, 0, ay, 0);
verifyNotEqual(testCase, FR1 - FL1, FR0 - FL0);                  % migration changes the geometric share
verifyEqual(testCase, (FR1 - FL1)/(FR0 - FL0), 1, 'AbsTol', 0.1);  % ...by a modest amount
% moment balance still exact with the migrated roll centres
[FL, FR, RL, RR] = four_corner_loads(veh, 0, ay, 0);
M = ((FR - FL)/2) * veh.track_front + ((RR - RL)/2) * veh.track_rear;
verifyEqual(testCase, M, veh.mass_total * ay * veh.cg_height, 'RelTol', 1e-10);
end

function testStaticCamberChangePropagatesThroughKinematics(testCase)
car = carDefault();
car2 = car; car2.setup.staticCamberFront_deg = -3.0;
v1 = build_vehicle(car); v2 = build_vehicle(car2);
verifyNotEqual(testCase, v1.car.derived.key, v2.car.derived.key);
[a1] = camber_toward_turn(v1, 8); [a2] = camber_toward_turn(v2, 8);
verifyGreaterThan(testCase, abs(a2 - a1), 0.5);
end
