function tests = test_shift_schedule
%TEST_SHIFT_SCHEDULE The held-gear shift schedule and the QSS gearshift
% torque cut (25 Oct 2026).
tests = functiontests(localfunctions);
end

function [veh, car] = fixture()
car = carDefault();
veh = build_vehicle(car);
end

function testScheduleIsMonotoneAndLegal(testCase)
[veh, ~] = fixture();
S = shift_schedule(veh.engine, veh.driveline, veh.wheel_radius);
nG = veh.driveline.n_gears;
verifyEqual(testCase, numel(S.V_up), nG - 1);
verifyTrue(testCase, issorted(S.V_up));
k = 2 * pi * veh.wheel_radius / 60;
G = gear_total_ratio(1:nG, veh.driveline);
for g = 1:nG - 1
    rpmBefore = S.V_up(g) * G(g) / k;        % in the old gear at the shift
    rpmAfter  = S.V_up(g) * G(g + 1) / k;    % in the new gear
    verifyLessThanOrEqual(testCase, rpmBefore, veh.engine.redline_rpm + 1e-6);
    verifyGreaterThanOrEqual(testCase, rpmAfter, veh.engine.min_usable_rpm - 1e-6);
end
% the shift sits where the two gears' wheel force curves cross (within the grid)
g = 1; V = S.V_up(g);
[F1] = forceInGear(V, g, veh); [F2] = forceInGear(V, g + 1, veh);
verifyEqual(testCase, F1, F2, 'RelTol', 0.08);
end

function F = forceInGear(V, g, veh)
k = 2 * pi * veh.wheel_radius / 60;
G = gear_total_ratio(g, veh.driveline);
F = engine_torque_cached(V * G / k, veh.engine) * G / veh.wheel_radius;
end

function testHysteresisHoldsTheGear(testCase)
[veh, ~] = fixture();
S = shift_schedule(veh.engine, veh.driveline, veh.wheel_radius);
V1 = S.V_up(1);
g = S.step(1, V1 + 0.1);        verifyEqual(testCase, g, 2);          % upshift just above the threshold
g = S.step(2, V1 - 0.3);        verifyEqual(testCase, g, 2);          % a small speed loss (the cut) does not downshift
g = S.step(2, 0.8 * V1);        verifyEqual(testCase, g, 1);          % well below: downshift
g = S.step(1, S.V_up(3) + 1);   verifyEqual(testCase, g, 4);          % skips through several thresholds
% memoryless gear and the trace agree on a monotone ramp
V = linspace(1, 45, 300);
verifyEqual(testCase, S.trace(V, false), S.gear(V));
% a speed trace that dips a little after each shift still shifts once per threshold
Vd = V; for i = 2:numel(V), if S.gear(V(i)) > S.gear(V(i-1)), Vd(i:min(i+2, end)) = Vd(i:min(i+2, end)) - 0.2; end, end
tr = S.trace(Vd, false);
verifyEqual(testCase, nnz(diff(tr) > 0), veh.driveline.n_gears - 1);
verifyEqual(testCase, nnz(diff(tr) < 0), 0);
end

function testAccelerationChargesEachUpshiftOnce(testCase)
[~, car] = fixture();
car.powertrain.driveline.shift_cut_s = 0.08;
car.powertrain.driveline.shiftCutInQSS = true;
a1 = runEvent(car, 'Acceleration');
car.powertrain.driveline.shiftCutInQSS = false;
a0 = runEvent(car, 'Acceleration');
g = a1.res.gear;
nUp = nnz(diff(g) > 0);
verifyGreaterThanOrEqual(testCase, nUp, 1);
verifyLessThanOrEqual(testCase, nUp, car.powertrain.driveline.n_gears - 1);
verifyEqual(testCase, nnz(diff(g) < 0), 0);                              % never a downshift in a standing start
dt = a1.res.lap_time - a0.res.lap_time;
verifyGreaterThan(testCase, dt, 0);
verifyLessThan(testCase, dt, nUp * 0.08 * 1.5 + 0.02);                   % at most the cut time plus the speed lost
% a cut costs less time than its duration: the car still covers ground while
% coasting, the loss is the speed deficit carried to the finish (~0.02-0.03 s
% per shift at FSAE speeds), so the bound is 20 % of the cut time
verifyGreaterThan(testCase, dt, nUp * 0.08 * 0.2);
end
