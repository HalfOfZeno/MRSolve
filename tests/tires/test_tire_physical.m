function tests = test_tire_physical
%TEST_TIRE_PHYSICAL Tyre uncertainty in physical terms (8 Nov 2026): the MF
% refit reproduces every sampled physical parameter, inadmissible curves are
% rejected, the physical ensemble is physically sane, and the MF 6.1
% pressure terms act exactly as specified. DESIGN.md sec 3.
tests = functiontests(localfunctions);
end

function testRoundTripPrior(testCase)
tp = tire_params_prior();
[t2, ok] = tireFromPhysical(tp, struct());
verifyTrue(testCase, ok);
for f = {'pDy1', 'pDy2', 'pKy1', 'pKy2', 'pCy1', 'pEy1', 'pVy3', 'pDy3', 'pDx1', 'pKx1', 'pCx1', 'pEx1', 'sigma_y0'}
    verifyEqual(testCase, t2.(f{1}), tp.(f{1}), 'RelTol', 1e-4, f{1});
end
end

function testRefitReproducesSampledPhysics(testCase)
tp = tire_params_prior();
E = tireEnsemble(tp, struct('mode', 'physical', 'nLHS', 10, 'seed', 7));
names = {'muY', 'loadSensY', 'Calpha', 'FzSat', 'aRatio', 'slideY', 'CgammaPerFz', 'camberOptimum_deg', 'sigmaY', 'CkappaPerFz', 'kRatio'};
for k = 1:numel(E)
    q = tirePhysicalParams(E(k).tp);
    for j = 1:numel(names)
        verifyEqual(testCase, q.(names{j}), E(k).f.(names{j}), 'RelTol', 1e-3, sprintf('%s %s', E(k).name, names{j}));
    end
    verifyTrue(testCase, tireModelChecks(E(k).tp).ok, E(k).name);
end
verifyEqual(testCase, numel(E), 1 + 2 * numel(tirePhysicalBox(tp).names) + 10);
end

function testInadmissibleCurveRejected(testCase)
% a nearly flat post-peak (slideY 0.95) cannot peak at 0.62 of the brush full-sliding angle (Guiggiani sec 2.10)
[~, ok, info] = tireFromPhysical(tire_params_prior(), struct('slideY', 0.95, 'aRatio', 0.62));
verifyFalse(testCase, ok);
verifyNotEmpty(testCase, info.reason);
verifyError(testCase, @() tireFromPhysical(tire_params_prior(), struct('muY', -1)), 'tireFromPhysical:values');
end

function testBrushBoundOnPeakSlip(testCase)
% every admissible member peaks no later than the brush full-sliding angle atan(3 mu Fz / C_alpha) (Guiggiani eq 10.94)
E = tireEnsemble(tire_params_prior(), struct('mode', 'physical', 'nLHS', 6, 'seed', 2));
for k = 1:numel(E)
    q = tirePhysicalParams(E(k).tp);
    verifyLessThanOrEqual(testCase, q.aRatio, 1 + 1e-6, E(k).name);
end
end

function testPressureTerms(testCase)
tp = tire_params_prior();
[~, ~, ~, d0] = tireForces(0, 0, [400 1000 2000], 0, tp, false);
tq = tp; tq.pressureNominal_kPa = 82.7; tq.pressure_kPa = 82.7;
tq.ppy1 = -0.8; tq.ppy3 = 0.1;
[~, ~, ~, d1] = tireForces(0, 0, [400 1000 2000], 0, tq, false);
verifyEqual(testCase, d1.Cy, d0.Cy, 'RelTol', 1e-12);                       % identity at the nominal pressure
tq.pressure_kPa = 82.7 * 1.2;                                               % dpi = 0.2
[~, ~, ~, d2] = tireForces(0, 0, [400 1000 2000], 0, tq, false);
verifyEqual(testCase, d2.Cy ./ d0.Cy, (1 - 0.8 * 0.2) * [1 1 1], 'RelTol', 1e-12);   % MF 6.1 (1 + ppy1 dpi), ppy2 = 0
verifyEqual(testCase, d2.muy ./ d0.muy, (1 + 0.1 * 0.2) * [1 1 1], 'RelTol', 1e-12);
verifyEqual(testCase, tirePressureIncrement(tq), 0.2, 'AbsTol', 1e-12);
verifyError(testCase, @() tirePressureIncrement(struct('pressure_kPa', -1, 'pressureNominal_kPa', 80)), 'tirePressureIncrement:bad');
% the vertical rate follows pfz1 in the transient model
car = carDefault(); car.tires.pressureNominal_kPa = 82.7; car.tires.pressure_kPa = 82.7 * 1.2; car.tires.pfz1 = 0.5;
veh = build_vehicle(car); M = transientBuildModel(car, veh);
verifyEqual(testCase, M.kt(1), getfield_or(car.tires, 'verticalRate_Npmm', 140) * 1000 * 1.1, 'RelTol', 1e-12);
end

function testBoxIsSourced(testCase)
B = tirePhysicalBox();
verifyEqual(testCase, numel(B.source), numel(B.names));
verifyTrue(testCase, all(B.lo < B.hi));
verifyTrue(testCase, all(B.nominal >= B.lo & B.nominal <= B.hi));
verifyTrue(testCase, all(~cellfun(@isempty, B.source)));
end

function testPhysicalEnsembleInRobustness(testCase)
% the physical mode flows through sweep/tyreRobustness (one factor, OAT only, to keep the test short)
car = carDefault();
R = tyreRobustness(car, struct('mode', 'physical', 'nLHS', 0, 'factors', {{'muY'}}));
verifyEqual(testCase, height(R.table), 3);
verifyTrue(testCase, all(isfinite(R.table.points)));
verifyGreaterThan(testCase, R.table.points(3), R.table.points(2));        % muY-hi scores more than muY-lo
end
