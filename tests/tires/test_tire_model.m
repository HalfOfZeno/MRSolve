function tests = test_tire_model
%TEST_TIRE_MODEL Physics-locking tests for the MF 5.2-style tyre model
% (tires/tireForces.m, tire_params_mf52.m) and its integration into the
% QSS pipeline. These are the properties any replacement data set must keep.
tests = functiontests(localfunctions);
end

function testDefaultSetPassesAllChecks(testCase)
tp = tire_params_mf52();
chk = tireModelChecks(tp);
fn = setdiff(fieldnames(chk), {'ok'});
for k = 1:numel(fn), verifyTrue(testCase, all(chk.(fn{k})), fn{k}); end
verifyTrue(testCase, chk.ok);
end

function testPeakForceNeverSaturatesInEnvelope(testCase)
% the defect of the old linear model: peak force must keep rising with load
tp = tire_params_mf52();
Fz = linspace(200, 2500, 200);
Fyp = tire_peak_forces(Fz, tp, 0);
verifyTrue(testCase, all(diff(Fyp) > 0));
[muy, ~] = tire_mu(Fz, tp);
verifyGreaterThan(testCase, muy(1), muy(end));            % but friction still falls with load
end

function testPeakEqualsAnalyticD(testCase)
% the peak of the pure-slip curve over alpha equals mu*Fz (+ SVy with camber)
tp = tire_params_mf52();
al = linspace(-15, 15, 3001);
for Fz = [400 1000 1800]
    for cam = [0 2 -2]
        [~, Fy] = tireForces(al, 0, Fz, -cam, tp);
        verifyEqual(testCase, max(Fy), tire_peak_forces(Fz, tp, cam), 'RelTol', 2e-3);
    end
end
end

function testCamberOptimumNearThreeDegrees(testCase)
tp = tire_params_mf52();
cam = linspace(0, 8, 401);
Fyp = tire_peak_forces(1000 * ones(size(cam)), tp, cam);
[~, i] = max(Fyp);
verifyGreaterThan(testCase, cam(i), 1.5); verifyLessThan(testCase, cam(i), 5);
verifyGreaterThan(testCase, Fyp(i) / Fyp(1), 1.02);       % a real gain at the optimum
verifyLessThan(testCase, Fyp(i) / Fyp(1), 1.15);          % but not a fantasy
end

function testValidityClamps(testCase)
tp = tire_params_mf52();
warning('off', 'tireValidity:clamped');
c = onCleanup(@() warning('on', 'tireValidity:clamped'));
[Fx, Fy] = tireForces(40, 0.9, 5000, -20, tp);                 % far outside
[Fx2, Fy2] = tireForces(15, 0.3, 2500, -6, tp);                % at the envelope
verifyEqual(testCase, [Fx Fy], [Fx2 Fy2], 'RelTol', 1e-12);
verifyTrue(testCase, all(isfinite([Fx Fy])));
verifyEqual(testCase, tireForces(5, 0.1, -100, 0, tp), 0);     % lifted wheel
end

function testQssPipelineWithMFTyres(testCase)
car = carDefault();
verifyEqual(testCase, car.tires.model, 'mf52');
veh = build_vehicle(car);
ggv = build_ggv(veh, 0:1:40);
verifyTrue(testCase, all(isfinite(ggv.ay_max)) && all(ggv.ay_max > 0));
verifyGreaterThan(testCase, max(ggv.ay_max) / 9.81, 1.3); verifyLessThan(testCase, max(ggv.ay_max) / 9.81, 2.6);
res = runEvent(car, 'Skidpad', struct('ggv', ggv, 'veh', veh));
verifyGreaterThan(testCase, res.res.lap_time, 3.8); verifyLessThan(testCase, res.res.lap_time, 6);
end

function testFitRecoversParameters(testCase)
% synthetic data from a perturbed set must be recovered by fitTireModel
tp = tire_params_mf52();
tpTrue = tp; tpTrue.pDy1 = 1.6; tpTrue.pDy2 = -0.25; tpTrue.pKy1 = 28; tpTrue.pCy1 = 1.3;
[Fz, al] = meshgrid([300 700 1100 1600], linspace(-12, 12, 25));
[~, Fy] = tireForces(al, 0, Fz, 0, tpTrue);
rng(3); Fy = Fy + 5 * randn(size(Fy));
data = struct('Fz', Fz(:), 'alpha_deg', al(:), 'Fy', Fy(:));
[tpFit, fit] = fitTireModel(data, tp);
verifyEqual(testCase, tpFit.pDy1, 1.6, 'AbsTol', 0.03);
verifyEqual(testCase, tpFit.pDy2, -0.25, 'AbsTol', 0.05);
verifyLessThan(testCase, fit.rmsFy, 12);
verifyTrue(testCase, fit.check.ok);
end
