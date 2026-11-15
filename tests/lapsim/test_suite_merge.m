function tests = test_suite_merge
%TEST_SUITE_MERGE Regression tests for the FSAE_Suspension_Sim + FSAE_LTS merge (28 Sep 2026):
% one car definition feeding both solvers, one load-transfer function, the
% kinematics cache, and the headless event runner.
tests = functiontests(localfunctions);
end

function testOneCarFeedsBothSolvers(testCase)
car = carDerive(carDefault());
vp  = vehicleParams(car);
veh = build_vehicle(car);
verifyEqual(testCase, veh.wheelbase,   vp.wheelbase / 1000,  'AbsTol', 1e-12);
verifyEqual(testCase, veh.track_front, vp.trackFront / 1000, 'AbsTol', 1e-12);
verifyEqual(testCase, veh.track_rear,  vp.trackRear / 1000,  'AbsTol', 1e-12);
verifyEqual(testCase, veh.mass_total,  vp.totalMass);
verifyEqual(testCase, veh.cg_height,   vp.cgHeight / 1000, 'AbsTol', 1e-12);
verifyEqual(testCase, veh.weight_dist_front, vp.frontWeightFraction);
verifyEqual(testCase, veh.brake_bias_front,  vp.frontBrakeBias);
% suspension-derived numbers come from THIS car's kinematics, not typed in
d = car.derived;
verifyEqual(testCase, veh.LLTD_front, d.LLTD_front, 'AbsTol', 1e-12);
verifyEqual(testCase, veh.roll_center_height_front_m, d.rcHeightFront_m, 'AbsTol', 1e-12);
verifyEqual(testCase, veh.roll_camber_coeff_front, d.rollCamberCoeffFront, 'AbsTol', 1e-12);
verifyEqual(testCase, veh.roll_gradient_deg_per_g, d.rollGradient_degPerG, 'AbsTol', 1e-12);
verifyTrue(testCase, d.motionRatioValid);            % v6: dampers compress in bump
verifyEqual(testCase, veh.wheelbase, 1.535, 'AbsTol', 1e-9);   % team-confirmed chassis
end

function testDerivedIsCachedAndStable(testCase)
car = carDerive(carDefault());
t = tic; car2 = carDerive(carDefault()); dt = toc(t);
verifyEqual(testCase, car2.derived.key, car.derived.key);
verifyLessThan(testCase, dt, 0.5);                    % memo/file hit, no re-solve
car3 = carDefault(); car3.setup.springRateFront_Npmm = car3.setup.springRateFront_Npmm * 1.2;
car3 = carDerive(car3);
verifyNotEqual(testCase, car3.derived.key, car.derived.key);
verifyGreaterThan(testCase, car3.derived.KphiFront_NmPerDeg, car.derived.KphiFront_NmPerDeg);
% brake bias IS a derivation input since 2026-10-05: the anti-dive / anti-lift
% percentages read it (computeAntiGeometry), so the key must change and the
% anti-dive number with it (the old test asserted the opposite and a
% brake-bias sweep reused the first bias's anti-dive)
car4 = carDefault(); car4.setup.brakeBiasFront = 0.7; car4 = carDerive(car4);
verifyNotEqual(testCase, car4.derived.key, car.derived.key);
verifyNotEqual(testCase, car4.derived.antiDiveFront_pct, car.derived.antiDiveFront_pct);
% ...while a damper click is not (nothing kinematic reads it): same key
car5 = carDefault(); car5.setup.damper.LSClicksFromClosed = 25; car5 = carDerive(car5);
verifyEqual(testCase, car5.derived.key, car.derived.key);
end

function testMergedLoadTransferReducesToTwoTerm(testCase)
% with zero unsprung mass the merged three-term function must equal the
% pre-merge FSAE_LTS two-term version exactly
veh = build_vehicle();
veh.unsprung_mass_per_corner = 0; veh.unsprung_cg_height_m = 0;
veh.kin.useRollCurves = false;               % v1 had fixed roll centres (no migration with roll)
[ax, ay] = meshgrid(linspace(-15, 10, 7), linspace(-18, 18, 9));
Fd = 300 * ones(size(ax));
[a1, b1, c1, d1, f1, r1, o1] = four_corner_loads(veh, ax, ay, Fd);
[a2, b2, c2, d2, f2, r2, o2] = four_corner_loads_v1(veh, ax, ay, Fd);
verifyEqual(testCase, [a1 b1 c1 d1 f1 r1], [a2 b2 c2 d2 f2 r2], 'AbsTol', 1e-9);
verifyEqual(testCase, o1, o2);
end

function testMergedLoadTransferConservesLoadAndMoment(testCase)
veh = build_vehicle();                       % 9 kg unsprung per corner from carDefault
verifyGreaterThan(testCase, veh.unsprung_mass_per_corner, 0);
ax = [0 3 -8]; ay = [12 -9 6]; Fd = [0 200 400];
[FL, FR, RL, RR, Ff, Fr] = four_corner_loads(veh, ax, ay, Fd);
total = veh.mass_total * 9.81 + Fd;
verifyEqual(testCase, FL + FR + RL + RR, total, 'RelTol', 1e-12);
verifyEqual(testCase, FL + FR, Ff, 'RelTol', 1e-12);
% roll-moment balance: sum over axles of (per-wheel transfer * track) = m*|ay|*h_cg
dF = (FR - FL) / 2;  dR = (RR - RL) / 2;
M = abs(dF .* veh.track_front + dR .* veh.track_rear);
verifyEqual(testCase, M, veh.mass_total * abs(ay) * veh.cg_height, 'RelTol', 1e-10);
end

function testMergedLoadTransferMatchesKinematicsSide(testCase)
% the kinematics-side computeLoadTransfer.m (per-wheel transfers) and the
% lap-sim-side four_corner_loads.m must give the same per-wheel numbers
% for the same car at the same lateral g (no aero, no ax)
car = carDerive(carDefault());  vp = vehicleParams(car);  veh = build_vehicle(car);
d = car.derived;
ayG = 1.2;
lt = computeLoadTransfer(vp, d.rcHeightFront_m*1000, d.rcHeightRear_m*1000, d.KphiFront_NmPerDeg, d.KphiRear_NmPerDeg, ayG);
veh.kin.useRollCurves = false;               % computeLoadTransfer uses the zero-roll roll centres
[FL, FR, ~, ~] = four_corner_loads(veh, 0, ayG*9.81, 0);
verifyEqual(testCase, (FR - FL)/2, lt.wheelTransferFrontN, 'RelTol', 1e-9);
verifyEqual(testCase, FL, lt.innerFrontWheelN, 'RelTol', 1e-9);
end

function testRunEventAllFour(testCase)
car = carDefault();
out = runAllEvents(car);
verifyGreaterThan(testCase, out.accel.res.lap_time, 3);  verifyLessThan(testCase, out.accel.res.lap_time, 6);
verifyGreaterThan(testCase, out.skidpad.res.lap_time, 4); verifyLessThan(testCase, out.skidpad.res.lap_time, 6);
verifyGreaterThan(testCase, out.autocross.res.lap_time, 40);
verifyGreaterThan(testCase, out.endurance.n_laps, 10);
verifyTrue(testCase, all(isfinite([out.accel.res.V, out.autocross.res.V])));
verifyEqual(testCase, height(out.summary), 1);
end
