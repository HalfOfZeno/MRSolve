function tests = test_tire_prior
%TEST_TIRE_PRIOR The no-TTC tyre prior and its uncertainty ensemble (24 Oct 2026).
tests = functiontests(localfunctions);
end

function testPriorPassesPhysicsChecks(testCase)
tp = tire_params_prior();
chk = tireModelChecks(tp);
verifyTrue(testCase, chk.ok);
verifyLessThan(testCase, tp.pDy1, tire_params_mf52().pDy1);     % asphalt, not the belt
verifyTrue(testCase, isfield(tp, 'unc') && all(tp.unc.lambdaMu == [0.85 1.08]));
end

function testEnsembleSpansTheBox(testCase)
tp = tire_params_prior();
E = tireEnsemble(tp, struct('nLHS', 5));
verifyEqual(testCase, numel(E), 1 + 2 * 6 + 5);
lo = E(strcmp({E.name}, 'lambdaMu-lo')).tp; hi = E(strcmp({E.name}, 'lambdaMu-hi')).tp;
verifyEqual(testCase, lo.pDy1, tp.pDy1 * 0.85, 'RelTol', 1e-12);
verifyEqual(testCase, hi.pDx1, tp.pDx1 * 1.08, 'RelTol', 1e-12);
verifyEqual(testCase, lo.pDy2, tp.pDy2 * 0.85, 'RelTol', 1e-12);     % lambda_mu scales the whole mu(Fz) curve
for k = 1:numel(E), verifyTrue(testCase, tireModelChecks(E(k).tp).ok, E(k).name); end
end

function testCarDefaultUsesThePrior(testCase)
car = carDefault();
verifyTrue(testCase, isfield(car.tires, 'unc'));
verifyEqual(testCase, car.tires.pDy1, 1.50, 'AbsTol', 1e-12);
end
