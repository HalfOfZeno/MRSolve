function tests = test_aeroBalanceEnvelope
%TEST_AEROBALANCEENVELOPE The migrating-CoP report (15 Nov 2026): a flat map gives one balance everywhere and says it is
% no evidence; a ride-height map moves the CoP with speed (heave) and with braking / traction (pitch) the way the map
% and the springs say.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
c = aeroConfig(buildCar('MR002G'), 'full', struct('cop', 0.35)); c.aero.map.enabled = true;
tc.TestData.flat = c;
c.aero.map = aeroMapExample(c.aero); tc.TestData.example = c;
end

function testFlatMapIsOneNumber(tc)
E = aeroBalanceEnvelope(tc.TestData.flat);
tc.verifyEqual(E.migration, 0, 'AbsTol', 1e-12);
tc.verifyEqual(E.copStatic, 0.35, 'AbsTol', 1e-12);
tc.verifyTrue(E.placeholder);
end

function testHeightsFallWithSpeedAndDive(tc)
E = aeroBalanceEnvelope(tc.TestData.example, struct('V_mps', [10 20 30], 'ax_g', [-1; 0; 1]));
tc.verifyTrue(all(diff(E.hF_mm, 1, 2) < 0, 'all'), 'downforce lowers the front with speed');
tc.verifyTrue(all(E.hF_mm(1, :) < E.hF_mm(2, :)), 'braking dives the nose');
tc.verifyTrue(all(E.hR_mm(3, :) < E.hR_mm(2, :)), 'traction squats the rear');
end

function testExampleMapMigratesTheBalance(tc)
% aeroMapExample moves the CoP forward as the front drops (kCoP > 0): dive and speed move it forward
E = aeroBalanceEnvelope(tc.TestData.example, struct('V_mps', [10 30], 'ax_g', [-1; 0; 1]));
tc.verifyGreaterThan(E.cop(1, 2), E.cop(2, 2));
tc.verifyGreaterThan(E.cop(2, 2), E.cop(2, 1));
tc.verifyGreaterThan(E.migration, 0.02);
tc.verifyTrue(E.placeholder, 'an example map is not evidence');
end
