function tests = test_lsd
%TEST_LSD Clutch-pack LSD (8 Nov 2026): the locking law against Gadola et al.
% 2021's reported torque bias, the open / locked / TBR limits in the QSS axle
% model and in the 7-DOF derivatives, the preload understeer moment, and the
% QSS ordering open / clutch-pack / spool. DESIGN.md sec 1.
tests = functiontests(localfunctions);
end

function testGadolaTorqueBias(testCase)
% Gadola et al. 2021 Fig 12 set-up: 45 deg on power, 30 deg off power, no preload -> TB 2.45 / 6.34
L = lsdParams(struct('rampDrive_deg', 45, 'rampCoast_deg', 30, 'preload_Nm', 0));
verifyEqual(testCase, L.TBRdrive, 2.45, 'RelTol', 0.005);
verifyEqual(testCase, L.TBRcoast, 6.34, 'RelTol', 0.005);
verifyEqual(testCase, L.Sd, (L.TBRdrive - 1) / (L.TBRdrive + 1), 'AbsTol', 1e-12);   % TB% = (TB-1)/(TB+1)
% steeper ramps lock less (80 deg ~ open, 30 deg heavy)
L80 = lsdParams(struct('rampDrive_deg', 80, 'rampCoast_deg', 80));
verifyLessThan(testCase, L80.Sd, 0.1);
verifyGreaterThan(testCase, L.Sc, L.Sd);
end

function testLockingLaw(testCase)
L = lsdParams(struct('preload_Nm', 40));
verifyEqual(testCase, lsdLockingTorque(L, 0, true), 40, 'AbsTol', 1e-12);              % breakaway = the preload
verifyEqual(testCase, lsdLockingTorque(L, 500), L.Tpre + L.Sd * 500, 'AbsTol', 1e-9);  % additive on power
verifyEqual(testCase, lsdLockingTorque(L, -200), L.Tpre + L.Sc * 200, 'AbsTol', 1e-9); % coast ramp off power
verifyGreaterThan(testCase, lsdLockingTorque(L, 500, true), lsdLockingTorque(L, 500));  % static > dynamic
Lm = lsdParams(struct('preload_Nm', 300, 'preloadMode', 'max', 'rampDrive_deg', 75));
verifyEqual(testCase, lsdLockingTorque(Lm, 500, true), 300, 'AbsTol', 1e-9);           % Gadola: ramp never beats preload
end

function testValidationIsLoud(testCase)
verifyError(testCase, @() lsdParams(struct('rampDrive_deg', 95)), 'lsdParams:angle');
verifyError(testCase, @() lsdParams(struct('preload_Nm', -1)), 'lsdParams:negative');
verifyError(testCase, @() lsdParams(struct('rampAngle', 45)), 'lsdParams:unknownField');
verifyError(testCase, @() lsdParams(struct('muStatic', 0.05, 'muDynamic', 0.08)), 'lsdParams:friction');
verifyError(testCase, @() lsdFromDriveline(struct('diff_type', 'torsen'), 0.23), 'lsdFromDriveline:type');
end

function testQssOpenLimit(testCase)
[sh, r] = shapeAndRadius();
Lo = lsdFromDriveline(struct('diff_type', 'open'), r);
D = lsdQssAxle(800, 2400, 500, 1500, 300, 15, 0, 1.2, Lo, sh);                         % straight line
verifyEqual(testCase, D.Fcap, 1600, 'RelTol', 1e-3);                                   % 2 min(x): Genta eq 4.31
verifyEqual(testCase, D.Mz, 0, 'AbsTol', 1e-9);
D = lsdQssAxle(800, 2400, 500, 1500, 300, 10, 10, 1.2, Lo, sh);                        % R = 10 m
verifyEqual(testCase, D.Fin, D.Fout, 'AbsTol', 1e-9);                                  % equal torques always
end

function testQssLockedLimit(testCase)
[sh, r] = shapeAndRadius();
Ls = lsdFromDriveline(struct('diff_type', 'locked'), r);
D = lsdQssAxle(800, 2400, 500, 1500, 300, 15, 1e-6, 1.2, Ls, sh);
verifyEqual(testCase, D.Fcap, 3200, 'RelTol', 1e-3);                                   % each wheel to its own limit
D5 = lsdQssAxle(800, 2400, 500, 1500, 300, 5, 5, 1.2, Ls, sh);                         % R = 5 m hairpin
verifyLessThan(testCase, D5.Fcap, 0.99 * 3200);                                        % the spool's corner-radius penalty
verifyLessThan(testCase, D5.Mz, -100);                                                 % big understeer moment (Smith ch 13)
verifyEqual(testCase, D5.state, 0);
end

function testQssReducesToTbr(testCase)
[sh, r] = shapeAndRadius();
for tbr = [1.5 3 5]
    Lt = lsdFromDriveline(struct('diff_type', 'lsd', 'diff_torque_bias_ratio', tbr), r);
    D = lsdQssAxle(800, 2400, 500, 1500, 300, 30, 0.01, 1.2, Lt, sh);                   % R = 90 km: t/R -> 0
    verifyEqual(testCase, D.Fcap, differential_axle_force(800, 2400, 'lsd', tbr), 'RelTol', 0.01);
end
end

function testQssPreloadUndersteer(testCase)
% constant speed in a corner: the inner wheel is the slower one, so the packs drive IT: understeer moment
[sh, r] = shapeAndRadius();
L = lsdFromDriveline(struct('diff_type', 'clutchpack', 'lsd', struct('preload_Nm', 60)), r);
D = lsdQssAxle(900, 2200, 550, 1450, 300, 10, 10, 1.2, L, sh);
verifyEqual(testCase, D.state, 1);
verifyEqual(testCase, D.dF, L.Fpre + L.Sd * 300, 'RelTol', 1e-9);
verifyLessThan(testCase, D.Mz, 0);
% at the traction limit the inner wheel spins up and the torque goes OUT: an into-the-turn moment
D2 = lsdQssAxle(900, 2200, 550, 1450, 0.98 * D.Fcap, 10, 10, 1.2, L, sh);
verifyGreaterThan(testCase, D2.Mz, 0);
end

function testTransientOpenAndLocked(testCase)
car = carDefault(); veh = build_vehicle(car);
x = zeros(28, 1); x(4) = 12; x(13:16) = 12 / veh.wheel_radius; x(15) = 1.02 * x(15); x(25:28) = 60;
ctrl = [0 1 0 2 0 0 0];
% open: equal shaft torques whatever the speed difference
v = veh; v.driveline.diff_type = 'open'; M = transientBuildModel(car, v);
[~, o] = transientDerivs(x, ctrl, M);
verifyEqual(testCase, o.Tdrive(3), o.Tdrive(4), 'AbsTol', 1e-9);
% locked (spool): the residual speed difference decays with the stick horizon, d(dOm)/dt = -dOm / h
v.driveline.diff_type = 'locked'; M = transientBuildModel(car, v);
[xd, ~] = transientDerivs(x, ctrl, M);
dOm = x(15) - x(16);
verifyEqual(testCase, xd(15) - xd(16), -dOm / M.lsdHorizon, 'RelTol', 1e-9);
% RK4 at 2 ms holds the lock (no chatter): speeds equal after 0.2 s
for k = 1:100, x = transientStep(x, ctrl, M, 0.002); end
verifyLessThan(testCase, abs(x(15) - x(16)), 1e-3);
end

function testTransientSlippingCapacity(testCase)
% a big speed difference: the packs slip and carry exactly their dynamic capacity, to the SLOWER wheel
car = carDefault(); veh = build_vehicle(car);
v = veh; v.driveline.diff_type = 'clutchpack'; v.driveline.lsd = struct('preload_Nm', 20);
M = transientBuildModel(car, v);
x = zeros(28, 1); x(4) = 12; x(13:16) = 12 / veh.wheel_radius; x(15) = x(15) + 40; x(25:28) = 60;   % RL 40 rad/s faster
ctrl = [0 1 0 2 0 0 0];
[~, o] = transientDerivs(x, ctrl, M);
Tax = sum(o.Tdrive(3:4));
capD = M.lsdTpre + M.lsdSd * max(Tax, 0);
verifyEqual(testCase, o.Tdrive(4) - o.Tdrive(3), capD, 'RelTol', 1e-9);
verifyGreaterThan(testCase, o.Tdrive(4), o.Tdrive(3));                                 % slower RR gets more
end

function testQssOrderingOpenClutchpackSpool(testCase)
% mid-corner: the more locking, the less lateral grip at low speed; corner exit: the more locking, the more traction
car = carDefault(); veh = build_vehicle(car);
V = 8; ay = zeros(1, 3); ax = zeros(1, 3); types = {'open', 'clutchpack', 'locked'};
for k = 1:3
    v = veh; v.driveline.diff_type = types{k}; v.driveline.qssDiffModel = 'kinematic';
    ay(k) = solve_ay_limit(v, V);
end
for k = 1:3
    v = veh; v.driveline.diff_type = types{k}; v.driveline.qssDiffModel = 'kinematic';
    ax(k) = solve_ax_limits(v, 12, 0.6 * ay(1));
end
verifyGreaterThanOrEqual(testCase, ay(1), ay(2)); verifyGreaterThan(testCase, ay(2), ay(3));
verifyLessThan(testCase, ax(1), ax(2)); verifyLessThanOrEqual(testCase, ax(2), ax(3));
% the open diff through the kinematic model equals the legacy capacity model (equal torques either way)
v = veh; v.driveline.diff_type = 'open';
verifyEqual(testCase, solve_ay_limit(v, V), ay(1), 'RelTol', 2e-3);
end

function testSearchSpace(testCase)
S = lsdSearchSpace();
for k = 1:numel(S)
    verifyGreaterThanOrEqual(testCase, S(k).default, S(k).lo); verifyLessThanOrEqual(testCase, S(k).default, S(k).hi);
    verifyNotEmpty(testCase, S(k).source);
end
verifyWarningFree(testCase, @() lsdParams(struct('rampDrive_deg', 30, 'rampCoast_deg', 80, 'preload_Nm', 170)));
end

function [sh, r] = shapeAndRadius()
sh = lsdSlipShape(tire_params_prior()); r = 0.2286;
end
