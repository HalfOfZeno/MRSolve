% MR005 (4 Nov 2026): the suite defaults to FS 2027; these regression checks pin the FSAE 2027 rows they were written on.
function tests = test_frameMR003
%TEST_FRAMEMR003 The MR003 additions (2 Nov 2026): rules / SES layer, frame
% stations, beam FE, aero configs, toe-link pricing, traction utilisation.
tests = functiontests(localfunctions);
end

function testRulesReproduceMR002ECAD(tc)
B = frameBaseMR002E(); B.ruleset = 'FSAE2027'; B.deriveEngineBay = false; B.deriveCockpit = false; S = frameStations(B, struct('dd', 162)); R = checkFrameRules(S);
v = @(rule) R.table.value(find(strcmp(R.table.rule, rule), 1));
verifyEqual(tc, v('F.5.6.4.a'), 55.0, 'AbsTol', 1.0);          % CAD report 55.01 (tangent definition differs by < 1 mm)
verifyEqual(tc, v('F.5.9.5'), 42.8, 'AbsTol', 1.0);            % CAD 42.8 deg
verifyEqual(tc, v('T.2.6.1'), 2.9, 'AbsTol', 0.2);             % shoulder belt 2.9 deg
verifyFalse(tc, R.allPass);                                    % MR002E half shaft 19.6 deg > 12
end

function testEngineCAD(tc)
% real CBR600RR surface: placement reproduces the team mount sketch; every tube >= 15 mm from the engine on MR003 stations
B = frameBaseMR002E(); B.ruleset = 'FSAE2027'; B.deriveEngineBay = false; S = frameStations(B, struct('dd', 162));
EG = partGeometry(S, 'engine'); verifyEqual(tc, [min(EG(:, 3)) max(EG(:, 3))], [80.9 640.1], 'AbsTol', 0.5);   % = ENGBOX Z 81..640
B2 = frameBaseMR003REF(); B2.ruleset = 'FSAE2027'; D = load(fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'tests', 'fixtures', 'MR003_layout_lean80.mat'));
R = checkFrameRules(frameStations(B2, D.S.v)); v = R.table.value(startsWith(R.table.check, 'Engine (CAD)'));
verifyGreaterThanOrEqual(tc, v, 15);
end

function testEngineBayDerived(tc)
B = frameBaseMR002E(); B.ruleset = 'FSAE2027'; B.deriveCockpit = false; B.useEngineCAD = false; S = frameStations(B, struct('dd', 162)); R = checkFrameRules(S);
v = @(n) R.table.value(find(strcmp(R.table.check, n), 1));
verifyEqual(tc, v('Engine to Main Hoop legs / rear rails (lateral)'), 15, 'AbsTol', 1e-9);
verifyEqual(tc, v('Shoulder-harness bar above the engine'), 15, 'AbsTol', 1e-9);
end

function testCockpitTemplates(tc)
% MR002E as built fails the T.1.1 opening template (550 mm wide part between the upper SIS); the derived MR003 width passes
B = frameBaseMR002E(); B.ruleset = 'FSAE2027'; B.deriveEngineBay = false; B.deriveCockpit = false; C = cockpitTemplates(frameStations(B, struct('dd', 162)));
verifyLessThan(tc, C.t11margin, 0); verifyGreaterThan(tc, C.t12margin, 0);
B2 = frameBaseMR002E(); B2.ruleset = 'FSAE2027'; C2 = cockpitTemplates(frameStations(B2, struct('dd', 162)));
verifyGreaterThanOrEqual(tc, C2.t11margin, -1e-6);
end

function testSESSizes(tc)
T = sesTubeCheck([], 'FSAE2027');
verifyTrue(tc, all([T.worst] >= -1e-3));
verifyEqual(tc, T(1).I, 11320, 'RelTol', 1e-3);                % 25 x 2.5 is the Size A example
end

function testFrameFEMass(tc)
B = frameBaseMR002E(); B.ruleset = 'FSAE2027'; T = frameTorsionFE(frameStations(B, struct('dd', 162)));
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

function testBuildTolerance(tc)
% ISO 13920 class-B build tolerance (chassis/buildTolerance.m) is added to the gate / packaging rows, not to SES rows
B = frameBaseMR003REF(); B.ruleset = 'FSAE2027'; S = frameStations(B, struct('dd', B.diff.x - B.L0));
R1 = checkFrameRules(S); R0 = checkFrameRules(S, struct('tolerance', false));
h = strcmp(R1.table.rule, 'F.5.6.4.a'); verifyEqual(tc, R1.table.margin(h) - R0.table.margin(h), 4, 'AbsTol', 1e-9);   % ISO 13920 B, 1000-2000: +-4 (16 Nov 2026; the 3 Nov table had 6)
s = strcmp(R1.table.rule, 'F.3.4.1'); verifyEqual(tc, R1.table.margin(s), R0.table.margin(s));
verifyEqual(tc, buildTolerance().tab, [16 23]);
[bF, ~, info] = frameCornerBoxes(S); verifyGreaterThan(tc, info.usis(1), S.sisLoZ + 2 * S.tubeR + 240 + 1.9);   % USIS band shrink +-2 (120-400)
end
