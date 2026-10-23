function tests = test_sweeps
%TEST_SWEEPS Phase 2 sweep registry: indexed paths, the hardpoint registry,
% 2-D maps, global (LHS / Sobol) sensitivity and the sweep metrics.
tests = functiontests(localfunctions);
end

function car = fixture()
persistent C
if isempty(C), C = carDerive(carDefault()); end
car = C;
end

function testNestedIndexPaths(testCase)
car = carDefault();
z = getNested(car, 'geometry.hpFront.tie.inner0(3)');
verifyEqual(testCase, z, car.geometry.hpFront.tie.inner0(3));
c2 = setNested(car, 'geometry.hpFront.tie.inner0(3)', z + 5);
verifyEqual(testCase, c2.geometry.hpFront.tie.inner0(3), z + 5);
verifyEqual(testCase, c2.geometry.hpFront.tie.inner0(1:2), car.geometry.hpFront.tie.inner0(1:2));   % the other elements untouched
verifyEqual(testCase, getNested(car, 'geometry.hpFront.tie.inner0(9)', -1), -1);                   % default on a bad index
verifyError(testCase, @() getNested(car, 'geometry.hpFront.tie.inner0(9)'), 'getNested:badIndex');
verifyError(testCase, @() setNested(car, 'geometry.hpFront(1).tie', 1), 'setNested:index');
s = setNested(struct(), 'a.b(2,3)', 7);
verifyEqual(testCase, size(s.a.b), [2 3]); verifyEqual(testCase, s.a.b(2, 3), 7);
end

function testHardpointRegistryResolves(testCase)
car = carDefault();
R = hardpointRegistry(car);
verifyEqual(testCase, height(R), 2 * 11 * 3);
for k = 1:height(R)
    v = getNested(car, char(R.path(k)));
    verifyTrue(testCase, isscalar(v) && isfinite(v));
    verifyEqual(testCase, v, 0.5 * (R.lo(k) + R.hi(k)), 'AbsTol', 1e-9);     % bounds centred on the current value
end
verifyTrue(testCase, all(R.sweepable));
verifyTrue(testCase, any(contains(R.label, "tie-rod inner Z")));
% a hardpoint move changes the derived kinematics (cache key includes it)
c2 = setNested(car, 'geometry.hpFront.tie.inner0(3)', car.geometry.hpFront.tie.inner0(3) - 60);
d1 = carDerive(car, 'standard'); d2 = carDerive(c2, 'standard');
verifyNotEqual(testCase, d1.derived.travelCurves.front.toe_deg(end), d2.derived.travelCurves.front.toe_deg(end));
end

function testSweep2DShapeAndMonotonicMass(testCase)
car = fixture();
o = struct('V_grid', 0:1:45);
out = carSweep2D(car, 'mass.car_kg', [205 225 245], 'mass.cgHeight_m', [0.24 0.28], 'Skidpad', o);
verifyEqual(testCase, size(out.Z), [2 3]);
verifyTrue(testCase, all(isfinite(out.Z(:))));
verifyTrue(testCase, all(diff(out.Z, 1, 2) > 0, 'all'));      % heavier -> slower at each CG height
verifyTrue(testCase, all(diff(out.Z, 1, 1) > 0, 'all'));      % higher CG -> slower at each mass
verifyEqual(testCase, out.best.x, 205); verifyEqual(testCase, out.best.y, 0.24);
verifyEqual(testCase, out.best.value + out.best.gain, out.base, 'AbsTol', 1e-12);
verifyEqual(testCase, out.names, {'value'});
end

function testGlobalSensitivitySignsLHS(testCase)
car = fixture();
o = struct('N', 10, 'seed', 3, 'V_grid', 0:1:45);
out = carGlobalSensitivity(car, {'mass.car_kg', 'tires.pDy1', 'mass.cgHeight_m'}, 'Skidpad', o);
verifyEqual(testCase, size(out.X), [10 3]); verifyEqual(testCase, size(out.Y), [10 1]);
verifyTrue(testCase, all(isfinite(out.Y)));
src = out.src; paths = {out.vars.path};
verifyGreaterThan(testCase, src(strcmp(paths, 'mass.car_kg')), 0);        % heavier -> slower
verifyLessThan(testCase, src(strcmp(paths, 'tires.pDy1')), 0);           % grippier -> faster
verifyGreaterThan(testCase, src(strcmp(paths, 'mass.cgHeight_m')), 0);   % higher CG -> slower
verifyGreaterThan(testCase, out.R2, 0.8);                                % smooth, near-linear over the box
verifyEqual(testCase, string(out.ranking.path(1)), "tires.pDy1");        % tyre grip dominates over the registry box
% Latin hypercube: one sample per stratum in every column
for j = 1:3
    strata = floor((out.X(:, j) - out.vars(j).lo) / (out.vars(j).hi - out.vars(j).lo) * 10);
    verifyEqual(testCase, sort(min(strata, 9))', 0:9);
end
end

function testGlobalSensitivitySobolIndices(testCase)
car = fixture();
o = struct('N', 4, 'method', 'sobol', 'seed', 5, 'V_grid', 0:1:45);
out = carGlobalSensitivity(car, {'mass.car_kg', 'tires.pDy1'}, 'Skidpad', o);
verifyEqual(testCase, size(out.X, 1), 4 * (2 + 2));
verifyTrue(testCase, all(isfinite([out.S1; out.ST])));
verifyTrue(testCase, ismember('ST', out.ranking.Properties.VariableNames));
verifyGreaterThan(testCase, out.ST(strcmp({out.vars.path}, 'tires.pDy1')), out.ST(strcmp({out.vars.path}, 'mass.car_kg')));
end

function testSweepMetricStabilityAndHandle(testCase)
car = fixture();
[v, names] = sweepMetric(car, 'Stability', struct('V', 15));
verifyTrue(testCase, isstruct(v) && all(ismember({'understeerGradient_degPerG', 'ayMaxTrim_g'}, names)));
verifyTrue(testCase, isfinite(v.ayMaxTrim_g) && v.ayMaxTrim_g > 1);
[w, n2] = sweepMetric(car, @(c, eo) c.mass.car_kg * 2, struct());
verifyEqual(testCase, w, car.mass.car_kg * 2); verifyEqual(testCase, n2, {'value'});
end
