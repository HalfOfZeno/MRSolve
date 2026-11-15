function tests = test_trimBand
%TEST_TRIMBAND The trim-band limit (L-S5-trimBand, user decision 15 Nov 2026): on MR002G's near-neutral limit plateau the
% exact-root scan jumps between 1.44 and 1.62 g on neighbouring bar pairs; the band moves smoothly, never reads below
% the stable fold the scan finds, and keeps its sideslip inside the window.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
warning('off', 'all'); c = aeroConfig(buildCar('MR002G'), 'full', struct('cop', 0.42));
c.structure.compliance.model = 'rigid'; c.setup.arbFront_NmPerDeg = 700 / 3;
tc.TestData.car = c; tc.TestData.V = 15.76; tc.TestData.o = struct('trimSolve', true, 'dmax', 20, 'side', -1);
end

function m = limitAt(tc, rear, method)
c = tc.TestData.car; c.setup.arbRear_NmPerDeg = rear; c.transient.trimMethod = method;
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
m = yawMomentDiagram(carDerive(c, 'standard'), tc.TestData.V, tc.TestData.o);
end

function testBandIsSmoothInTheRearBar(tc)
r = [0 50 100 150]; a = arrayfun(@(x) limitAt(tc, x, 'band').ayMaxTrim_g, r);
tc.verifyLessThan(max(abs(diff(a))), 0.02, sprintf('band limit %s g over rear bars %s', mat2str(a, 4), mat2str(r)));
end

function testBandNotBelowTheStableFold(tc)
mb = limitAt(tc, 100, 'band'); ms = limitAt(tc, 100, 'scan');
tc.verifyGreaterThanOrEqual(mb.ayMaxTrim_g, ms.ayMaxTrim_g - 1e-3);
tc.verifyEqual(mb.method, 'trimBand'); tc.verifyEqual(ms.method, 'trimSolve');
end

function testBandStaysInTheWindow(tc)
m = limitAt(tc, 200, 'band');
tc.verifyLessThanOrEqual(abs(m.limitPoint.beta_deg), 8 + 1e-9, 'no drift states');
tc.verifyEqual(m.Ntol_Nm, 0.01 * 9.81 * tc.TestData.car.geometry.wheelbase_m * buildCar('MR002G').mass.total_kg, 'RelTol', 0.05);
end
