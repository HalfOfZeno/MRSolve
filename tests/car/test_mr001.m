function tests = test_mr001
%TEST_MR001 The MR001 iteration: seed geometry from the inputs alone, the
% confirmation ledger, and that the seed car runs the suite (25 Oct 2026).
% Uses a scratch ledger (MR001_LEDGER env var) so the real record in
% reports/MR001 is never touched.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
testCase.TestData.ledger0 = getenv('MR001_LEDGER');
f = [tempname '_mr001_ledger.json'];
setenv('MR001_LEDGER', f);
testCase.TestData.file = f;
end

function teardownOnce(testCase)
if isfile(testCase.TestData.file), delete(testCase.TestData.file); end
setenv('MR001_LEDGER', testCase.TestData.ledger0);
end

function testSeedComesFromTheInputsOnly(testCase)
car = carMR001(struct('applyLedger', false));
verifyEqual(testCase, car.meta.name, 'MR001');
hpF = car.geometry.hpFront; hpR = car.geometry.hpRear;
verifyEqual(testCase, hpF.wheel.center0, [0, car.geometry.trackFront_m*500, car.geometry.wheelRadius_m*1000], 'AbsTol', 1e-9);
verifyEqual(testCase, hpR.wheel.center0, [car.geometry.wheelbase_m*1000, car.geometry.trackRear_m*500, car.geometry.wheelRadius_m*1000], 'AbsTol', 1e-9);
% no v6 coordinate survives: the v6 front upper ball joint / lower pickup are not in the seed
v6 = frontHardpoints();
verifyNotEqual(testCase, hpF.upper.ballJoint0, v6.upper.ballJoint0);
verifyNotEqual(testCase, hpF.lower.axisPoint, v6.lower.axisPoint);
verifyEqual(testCase, hpF.compliance.toePerFy, 0);
verifyEqual(testCase, car.structure.compliance.model, 'derived');
% a different wheelbase moves the whole rear corner with it
car2 = carMR001(struct('applyLedger', false)); car2.geometry.wheelbase_m = 1.60;
[~, hpR2] = mr001Seed(car2);
verifyEqual(testCase, hpR2.lower.ballJoint0(1) - hpR.lower.ballJoint0(1), 65, 'AbsTol', 1e-9);
end

function testSeedCarDerivesAndPassesRules(testCase)
car = carMR001(struct('applyLedger', false));
car = carDerive(car, 'standard', true);
d = car.derived;
verifyGreaterThan(testCase, d.usableTravelFront_mm, 50);              % V.3.1.1
verifyGreaterThan(testCase, d.usableTravelRear_mm, 50);
verifyGreaterThan(testCase, d.maxSteerOuter_deg, 21);                 % the 9 m hairpin
rules = checkRules(car);
verifyTrue(testCase, rules.allPass);
[cF, cR, src] = carCompliance(car);
verifyEqual(testCase, src, 'derived');
verifyLessThan(testCase, abs(cF.toePerFy) * 1000, 3);                 % deg per kN: sane, unlike v6's apex
verifyLessThan(testCase, abs(cR.toePerFy) * 1000, 3);
end

function testLedgerRoundTrip(testCase)
L = mr001Ledger('reset');
verifyGreaterThan(testCase, height(L), 100);
verifyTrue(testCase, all(strcmp(L.status, 'unconfirmed') | strcmp(L.status, 'output')));
verifyTrue(testCase, any(strcmp(L.path, 'powertrain.driveline.gear_ratios(3)')));
verifyTrue(testCase, any(strcmp(L.path, 'mass.components(2).mass_kg')));
verifyEqual(testCase, L.status{strcmp(L.path, 'geometry.hpFront')}, 'output');
% confirm a scalar, a gear ratio, a component mass and an identity string
[car, L] = mr001Confirm('geometry.wheelbase_m', 1.560, 'unit test');
verifyEqual(testCase, car.geometry.wheelbase_m, 1.560);
verifyEqual(testCase, car.geometry.hpRear.wheel.center0(1), 1560, 'AbsTol', 1e-9);   % the seed followed the input
verifyEqual(testCase, L.status{strcmp(L.path, 'geometry.wheelbase_m')}, 'confirmed');
car = mr001Confirm('powertrain.driveline.gear_ratios(6)', 28/24, 'unit test', '', 'candidate');
verifyEqual(testCase, car.powertrain.driveline.gear_ratios(6), 28/24, 'AbsTol', 1e-12);
verifyEqual(testCase, car.powertrain.driveline.n_gears, 6);
car = mr001Confirm('mass.components(2).mass_kg', 57.3, 'unit test');
verifyEqual(testCase, car.mass.components(2).mass_kg, 57.3);
verifyEqual(testCase, car.mass.components(2).tag, 'REAL');
car = mr001Confirm('tires.identity', 'Hoosier 16x7.5-10 LCO', 'unit test');
verifyEqual(testCase, car.tires.identity, 'Hoosier 16x7.5-10 LCO');
% a fresh load reproduces the same car (the ledger is the record)
car2 = carMR001();
verifyEqual(testCase, car2.geometry.wheelbase_m, 1.560);
verifyEqual(testCase, car2.mass.components(2).mass_kg, 57.3);
verifyEqual(testCase, car2.tires.identity, 'Hoosier 16x7.5-10 LCO');
S = mr001Status('next');
verifyFalse(testCase, any(strcmp(S.path, 'geometry.wheelbase_m')));          % confirmed rows leave the queue
verifyTrue(testCase, any(strcmp(S.path, 'powertrain.driveline.gear_ratios(6)')));   % candidates stay in it
verifyError(testCase, @() mr001Confirm('no.such.path', 1, 'x'), 'mr001Confirm:path');
end
