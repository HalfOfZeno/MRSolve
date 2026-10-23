function tests = test_design_modules
%TEST_DESIGN_MODULES Smoke tests for the solver-driven design modules added
% 24 Oct 2026: tyreRobustness, designAero, optimizeMassLayout, benchFromCar.
tests = functiontests(localfunctions);
end

function testBenchFromCar(testCase)
car = carDefault();
b = benchFromCar(car, 0.97);
a = runAllEvents(car, b);
verifyGreaterThan(testCase, a.total.sum, 0);
verifyLessThan(testCase, a.total.sum, 675);
end

function testTyreRobustnessRankingSurvives(testCase)
car = carDefault();
carB = car; carB.mass.components(1).mass_kg = carB.mass.components(1).mass_kg + 20;   % a 20 kg heavier chassis must never win
carB.mass = rmfield(carB.mass, 'fromComponents'); carB = carRederiveTotals(carB);
R = tyreRobustness({'light', car; 'heavy', carB}, struct('nLHS', 0));
verifyEqual(testCase, R.winRate(1), 1);
verifyTrue(testCase, strcmp(R.tornado.factor{1}, 'lambdaMu'));   % grip level is the dominant unknown
end

function testDesignAeroSmoke(testCase)
car = carDefault();
D = designAero(car, struct('ClA', [0 2 4], 'CoP', [0.35 0.45], 'LD', 3.5, 'robust', false));
verifyEqual(testCase, size(D.points), [3 1]);
verifyGreaterThan(testCase, D.points(2), D.points(1));            % downforce helps at the levels an FSAE car can reach
verifyTrue(testCase, D.wings.frontWing.chord_m > 0 && D.wings.rearWing.chord_m > 0);
verifyTrue(testCase, D.targetClA <= D.achievableClA.total + 1e-9);
end

function testMassLayoutUsesBoxesAndMap(testCase)
car = carDefault();
ff = 0.40:0.05:0.55; hh = 0.22:0.05:0.32;
[FF, HH] = meshgrid(ff, hh);
map = struct('frontFrac', ff, 'cgH', hh, 'points', 500 - 300 * (HH - 0.22) - 100 * (FF - 0.46).^2);   % synthetic: low and 46 % front wins
[car2, R] = optimizeMassLayout(car, struct('map', map, 'wIzz', 0));
L = layoutEnvelope(car);
for k = 1:numel(L)
    r = find(strncmpi({car2.mass.components.name}, L(k).name, numel(L(k).name)), 1);
    if isempty(r) || contains(L(k).name, 'wing'), continue; end            % the wings are held by default (aero places them)
    c = car2.mass.components(r);
    verifyTrue(testCase, c.x_mm >= L(k).x(1) - 1e-6 && c.x_mm <= L(k).x(2) + 1e-6, [L(k).name ' x']);
    verifyTrue(testCase, c.z_mm >= L(k).z(1) - 1e-6 && c.z_mm <= L(k).z(2) + 1e-6, [L(k).name ' z']);
end
verifyLessThanOrEqual(testCase, R.J, R.J0 + 1e-9);
verifyLessThan(testCase, R.after.cgHeight_m, R.before.cgHeight_m + 1e-9);
verifyTrue(testCase, car2.mass.useComponents);
end
