function tests = test_transient_review
%TEST_TRANSIENT_REVIEW Physics-locking tests for the debug-review fixes of
% the transient model (29 Sep 2026): unsprung lateral transfer, wheel-lift
% force conservation, spring integral, hold flag, engine-inertia coupling,
% longitudinal slip relaxation, symmetric camber envelope, counter-steer
% sign, and the sweep totals.
tests = functiontests(localfunctions);
end

function [car, veh, M] = fixture()
persistent C V MM
if isempty(C)
    C = carDerive(carDefault()); V = build_vehicle(C); MM = transientBuildModel(C, V); MM.useMex = transientMexOk(MM);
end
car = C; veh = V; M = MM;
end

function testSteadyCornerLoadsMatchQss(testCase)
% the constrained steady turn at 1 g must reproduce the QSS four-corner
% loads (same tyres, same roll centres, same unsprung split) within 3 %
[car, veh, M] = fixture();
ay = 9.81; V = 14;
[d, b] = trimSteer(M, V, ay);
[ayS, ~, o] = steadyStateTurn(M, V, b, d);
verifyEqual(testCase, ayS, ay, 'AbsTol', 0.02);
Fd = o.Fdown;
[FL, FR, RL, RR] = four_corner_loads(veh, 0, ay, Fd);
verifyEqual(testCase, o.Fz, [FL FR RL RR], 'RelTol', 0.03);
verifyEqual(testCase, sum(o.Fz), M.m * M.g + Fd, 'RelTol', 1e-6);
end

function testLiftedWheelConservesVerticalForce(testCase)
% hold the body so far rolled that an inner wheel lifts: the tyres must
% still carry exactly the weight (the lifted corner's deficit moves to the
% other corners through the body), and the lifted tyre carries nothing
[~, ~, M] = fixture();
x = zeros(M.nStates, 1); x(4) = 10; x(13:16) = 10 / M.R; x(8) = -deg2rad(6);   % 6 deg roll to the right
[~, o] = transientDerivs(x, [0 0 0 3 0 0 1], M);
verifyGreaterThan(testCase, nnz(o.lift < 0), 0);                              % at least one corner lifted
verifyEqual(testCase, min(o.Fz), 0, 'AbsTol', 1e-9);
% force on the body = suspension force + lift deficit; heave acceleration
% follows from that, i.e. no phantom pull from a tyre in tension
FbodySum = sum(o.Fsusp + o.lift);
verifyEqual(testCase, o.zdd, (FbodySum - M.ms * M.g - o.Fdown) / M.ms, 'AbsTol', 1e-9);
end

function testSpringForceIsIntegralOfWheelRate(testCase)
[~, ~, M] = fixture();
tg = M.trvGrid0:M.trvGridD:80;
i0 = find(tg == 0, 1);
verifyEqual(testCase, M.FkTab(i0, :), [0 0 0 0], 'AbsTol', 1e-9);
dF = diff(M.FkTab(:, 1)) / (M.trvGridD / 1000);          % N per m
verifyEqual(testCase, dF, 0.5 * (M.kwF(1:end-1) + M.kwF(2:end))', 'RelTol', 1e-9);
verifyTrue(testCase, all(diff(M.FkTab(:, 3)) > 0));       % monotonic in compression
end

function testHoldFlagRemovesLongitudinalTransfer(testCase)
[~, ~, M] = fixture();
x = zeros(M.nStates, 1); x(4) = 15; x(13:16) = 15 / M.R;
[~, o0] = transientDerivs(x, [0 0 0 3 0 -2000 0], M);   % braking share applied
[~, o1] = transientDerivs(x, [0 0 0 3 0 -2000 1], M);   % held speed: no longitudinal transfer
verifyGreaterThan(testCase, o0.Fz(1) + o0.Fz(2), o1.Fz(1) + o1.Fz(2));      % dive loads the front when not held
verifyEqual(testCase, o1.Fz(1) + o1.Fz(2), o1.Fz(3) + o1.Fz(4) - (M.Ws(3) + M.Ws(4) + M.Wu(3) + M.Wu(4) - M.Ws(1) - M.Ws(2) - M.Wu(1) - M.Wu(2)), 'AbsTol', 60);
verifyLessThan(testCase, abs(o1.thdd), abs(o0.thdd));
end

function testEngineInertiaCouplesDrivenWheelsOnly(testCase)
% a torque applied to one driven wheel accelerates the other through the
% reflected engine inertia; an undriven wheel is unaffected
[~, ~, M] = fixture();
assumeTrue(testCase, M.Ie > 0, 'no crank inertia in this car');
x = zeros(M.nStates, 1); x(4) = 15; x(13:16) = 15 / M.R;
x(21:24) = 0;
M2 = M; M2.useMex = false;
[xd0] = transientDerivs(x, [0 0 0 3 0 0 0], M2);
x2 = x; x2(15) = x(15) * 1.02;                              % RL spins 2 % faster -> its tyre brakes it
[xd1] = transientDerivs(x2, [0 0 0 3 0 0 0], M2);
verifyNotEqual(testCase, xd1(15), xd0(15));
verifyNotEqual(testCase, xd1(16), xd0(16));               % RR reacts through the coupled inertia
verifyEqual(testCase, xd1(13:14), xd0(13:14), 'AbsTol', 1e-9);   % fronts do not
end

function testSlipRatioRelaxes(testCase)
% the slip-ratio state moves toward its kinematic value at the rate V/sigma_x
[~, ~, M] = fixture();
x = zeros(M.nStates, 1); x(4) = 10; x(13:16) = 10 / M.R * 1.05;   % 5 % positive slip kinematically
xd = transientDerivs(x, [0 0 0 3 0 0 0], M);
% rate = (contact-patch speed, the faster of |omega R| and V) / sigma_x
verifyEqual(testCase, xd(21:24), 0.05 * 10.5 / M.sigmaX * ones(4, 1), 'RelTol', 1e-6);   % kappa_ss = (omega R - Vx)/Vx = 0.05
end

function testCamberEnvelopeIsSymmetric(testCase)
tp = tire_params_mf52();
verifyEqual(testCase, tp.valid.camber_deg(1), -tp.valid.camber_deg(2));
% left and right wheels with the same SAE camber give mirror-image camber thrust
[~, FyR] = tireForces(0, 0, 800, -3, tp);      % right wheel, SAE -3 = ISO -3
[~, FyL] = tireForces(0, 0, 800, +3, tp);      % left wheel, SAE -3 = ISO +3
verifyEqual(testCase, FyL, -FyR, 'AbsTol', 1e-9);
end

function testCounterSteerFollowsVelocityVector(testCase)
% the driver's sideslip term must steer toward the velocity vector: with
% the car sliding nose-left of its velocity (beta < 0) the command turns right
car = carDefault(); car = carDerive(car); veh = build_vehicle(car); M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
man = struct('name', 'straight', 'V0', 15, 'tEnd', 0.05, 'path', straightPath(), 'speedFcn', @(t, s) 15);
opts = struct('veh', veh, 'M', M, 'log_dt', 0.002);
res = maneuverSim(car, man, opts);
verifyLessThan(testCase, max(abs(res.delta_deg)), 0.5);                       % straight running: no steer
% now start with a sideslip: v < 0 (velocity to the right of the nose)
man2 = man; man2.initialSideslip_deg = -5;
res2 = maneuverSim(car, man2, opts);
verifyLessThan(testCase, min(res2.delta_deg), -1);                           % steers right (counter-steer) within 50 ms
verifyLessThan(testCase, res2.delta_deg(3), 0);                               % ...and from the first steps
end

function p = straightPath()
x = 0:0.5:60; p = struct('x', x, 'y', zeros(size(x)), 'heading', zeros(size(x)), 'kappa', zeros(size(x)), 's', x, 'length', 60, 'closed', false);
end

function testSweepMetricRederivesTotals(testCase)
car = carDefault();
c2 = setNested(car, 'mass.car_kg', car.mass.car_kg + 30);
v1 = sweepMetric(c2, @(c, eo) c.mass.total_kg, struct());
verifyEqual(testCase, v1, car.mass.total_kg + 30);
end
