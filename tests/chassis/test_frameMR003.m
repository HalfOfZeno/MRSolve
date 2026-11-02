function tests = test_frameMR003
%TEST_FRAMEMR003 The MR003 additions (2 Nov 2026): rules / SES layer, frame
% stations, beam FE, aero configs, toe-link pricing, traction utilisation.
tests = functiontests(localfunctions);
end

function testRulesReproduceMR002ECAD(tc)
B = frameBaseMR002E(); B.deriveEngineBay = false; S = frameStations(B, struct('dd', 162)); R = checkFrameRules(S);
v = @(rule) R.table.value(find(strcmp(R.table.rule, rule), 1));
verifyEqual(tc, v('F.5.6.4.a'), 55.0, 'AbsTol', 1.0);          % CAD report 55.01 (tangent definition differs by < 1 mm)
verifyEqual(tc, v('F.5.9.5'), 42.8, 'AbsTol', 1.0);            % CAD 42.8 deg
verifyEqual(tc, v('T.2.6.1'), 2.9, 'AbsTol', 0.2);             % shoulder belt 2.9 deg
verifyFalse(tc, R.allPass);                                    % MR002E half shaft 19.6 deg > 12
end

function testEngineBayDerived(tc)
B = frameBaseMR002E(); S = frameStations(B, struct('dd', 162)); R = checkFrameRules(S);
v = @(n) R.table.value(find(strcmp(R.table.check, n), 1));
verifyEqual(tc, v('Engine to Main Hoop legs / rear rails (lateral)'), 15, 'AbsTol', 1e-9);
verifyEqual(tc, v('Shoulder-harness bar above the engine'), 15, 'AbsTol', 1e-9);
end

function testSESSizes(tc)
T = sesTubeCheck();
verifyTrue(tc, all([T.worst] >= -1e-3));
verifyEqual(tc, T(1).I, 11320, 'RelTol', 1e-3);                % 25 x 2.5 is the Size A example
end

function testFrameFEMass(tc)
B = frameBaseMR002E(); T = frameTorsionFE(frameStations(B, struct('dd', 162)));
verifyEqual(tc, T.mass_kg, 29.7, 'AbsTol', 1.5);                % CAD beam model 29.73 kg of tubes
verifyGreaterThan(tc, T.K_NmPerDeg, 500);
end

function testAeroConfigs(tc)
c = carMR002Eref(); n = aeroConfig(c, 'none'); f = aeroConfig(c, 'full');
verifyEqual(tc, n.aero.CL, 0); P = massProperties(f);
verifyEqual(tc, f.aero.CoP_front_frac, P.frontFraction, 'AbsTol', 1e-9);
verifyLessThan(tc, massProperties(n).total_kg, P.total_kg);
end

function testToeLinkRatioMR002E(tc)
c = carMR002Eref(); rp = rankedParams(c, 'rear'); d = evaluateCornerR(hpToCorner(c.geometry.hpRear, rp, 'rear'), rp);
verifyEqual(tc, d.toeLinkRatio, 3.0, 'AbsTol', 0.1);           % handoff: 3.0 kN per kN of tyre Fy
end

function testTractionUtil(tc)
veh.car.powertrain.control = struct('tc', true, 'launch', false);
u = tractionUtil(veh, [2 20]); verifyEqual(tc, u, [0.85 0.97]);
veh2.car = struct(); verifyEqual(tc, tractionUtil(veh2, 5), 1);
end
