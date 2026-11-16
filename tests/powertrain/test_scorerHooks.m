function tests = test_scorerHooks
%TEST_SCORERHOOKS The two sensitivity hooks of the intake / exhaust rev B data (16 Nov 2026): engine.torqueScale (D4,
% engine_torque_restricted) and engine.upshift_rpm (D11, wheel_force_at_speed + shift_schedule). Absent = unchanged.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
car = buildCar('MR002G'); veh = build_vehicle(car); tc.TestData.veh = veh;
end

function testTorqueScaleScalarAndBand(tc)
ep = tc.TestData.veh.engine; rpm = 4000:250:14000; T0 = engine_torque_restricted(rpm, ep);
e1 = ep; e1.torqueScale = 1.01; tc.verifyEqual(engine_torque_restricted(rpm, e1), 1.01 * T0, 'RelTol', 1e-12);
e2 = ep; e2.torqueScale = struct('rpm', [7900 8000 10000 10100], 'scale', [1 1.02 1.02 1]);
T2 = engine_torque_restricted(rpm, e2); in = rpm >= 8000 & rpm <= 10000; out = rpm <= 7900 | rpm >= 10100;
tc.verifyEqual(T2(in), 1.02 * T0(in), 'RelTol', 1e-12); tc.verifyEqual(T2(out), T0(out), 'RelTol', 1e-12);
tc.verifyEqual(engine_torque_cached(rpm, e1), 1.01 * engine_torque_cached(rpm, ep), 'RelTol', 1e-3, 'the cache keys on the scale');
end

function testUpshiftRpmCapsEveryGearButTop(tc)
veh = tc.TestData.veh; ep = veh.engine; dl = veh.driveline; V = (2:0.25:40)';
[F0, ~, g0] = wheel_force_at_speed(V, ep, dl, veh.wheel_radius);
e = ep; e.upshift_rpm = 13000; [F1, r1, g1] = wheel_force_at_speed(V, e, dl, veh.wheel_radius);
tc.verifyTrue(all(r1(g1 < dl.n_gears) <= 13000 + 1e-9), 'no gear but the top above the shift rpm');
tc.verifyTrue(all(F1 <= F0 + 1e-9), 'the capped driver never has more force than the optimal one');
tc.verifyTrue(any(g1 ~= g0), 'the cap changes the gear somewhere');
S0 = shift_schedule(ep, dl, veh.wheel_radius); S1 = shift_schedule(e, dl, veh.wheel_radius);
G = gear_total_ratio(1:dl.n_gears, dl); k = 2 * pi * veh.wheel_radius / 60;
tc.verifyTrue(all(S1.V_up <= 13000 * k ./ G(1:end-1) + 1e-9)); tc.verifyTrue(all(S1.V_up <= S0.V_up + 1e-9));
end
