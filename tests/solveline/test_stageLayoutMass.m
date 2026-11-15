function tests = test_stageLayoutMass
%TEST_STAGELAYOUTMASS Stage 3 'Layout + mass' (Step 6, 15 Nov 2026), evaluate mode: the legacy car's stations are
% reproduced exactly, the verdict is the rule layer's, and the optimize mode is refused until it is wired.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.TestData.rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', suiteRoot());
tc.TestData.def = stageLayoutMass();
end

function out = runOn(tc, id, sopts)
spec = struct('kind', 'name', 'id', id, 'hash', 'test');
in = tc.TestData.def.inputs(spec, struct(), sopts, tc.TestData.rc);
out = stageLayoutMass(spec, in, tc.TestData.rc);
end

function testDefinition(tc)
def = tc.TestData.def;
tc.verifyEqual(def.name, 'layoutMass');
tc.verifyTrue(all(ismember({'mode', 'configs', 'rules', 'cv', 'surfaceFile', 'search', 'ctx'}, def.options)));
end

function testLegacyStationsAreTheCadBase(tc)
% MR002F is drawn on the MR002E CAD layout: no station moves, the diff sits where its CAD row puts it
out = runOn(tc, 'MR002F', struct());
B = frameBaseMR002E(); v = out.stations.v;
tc.verifyEqual([v.dxD v.dzH v.dFH v.dMH v.gE], zeros(1, 5));
tc.verifyEqual([v.lean v.L], [B.mh.lean B.L0]);
tc.verifyEqual(v.dd, 1712 - B.L0, 'AbsTol', 1e-9);
tc.verifyEqual(out.S.diff.x, 1712, 'AbsTol', 1e-9);
tc.verifyEqual(out.halfShaft.diffBehindAxle_mm, 162, 'AbsTol', 1e-9);
end

function testMassPropertiesMatchTheCar(tc)
out = runOn(tc, 'MR002G', struct('configs', {{'full'}}));
P = massProperties(aeroConfig(buildCar('MR002G'), 'full'));
tc.verifyEqual(out.mass.total_kg, P.total_kg, 'AbsTol', 1e-9);
tc.verifyEqual(out.mass.frontFraction, P.frontFraction, 'AbsTol', 1e-12);
tc.verifyEqual(out.frame.K_NmPerDeg, buildCar('MR002G').chassis.torsionalStiffness_NmPerDeg);
end

function testGateIsTheRuleLayer(tc)
out = runOn(tc, 'MR002G', struct('cv', struct('articulationMax_deg', 90, 'plungeMax_mm', 1e3)));   % CV out of the way
g = tc.TestData.def.gate(out);
bad = ~out.rules.pass & ismember(out.rules.kind, {'gate', 'pack'});
tc.verifyEqual(g.pass, ~any(bad));
tc.verifyEqual(g.metrics.nFail, nnz(bad));
tc.verifyTrue(any(contains(g.warnings, 'data needed: CV joint rating')), 'the CV joint rating is asked for');
end

function testHalfShaftGeometry(tc)
% MR002F: diff flange (1712, +-150, 255.8), rear wheel centre (1550, 605, 255.832): plan angle atan(162 / 455)
out = runOn(tc, 'MR002F', struct());
hs = out.halfShaft;
tc.verifyEqual(hs.planAngle_deg, atand(162 / 455), 'AbsTol', 1e-6);
tc.verifyEqual(hs.elevationStatic_deg, atand(0.032 / 455), 'AbsTol', 1e-6);
tc.verifyEqual(hs.plunge_mm(hs.travel_mm == 0), 0, 'AbsTol', 1e-12);
tc.verifyGreaterThan(hs.maxArticulation_deg, hs.planAngle_deg, 'travel adds elevation to the plan angle');
tc.verifyEqual(hs.cvLimits.articulationMax_deg, 12); tc.verifyEqual(hs.cvLimits.articulationReport_deg, 22);
tc.verifyNotEmpty(hs.staleHardpoint, 'the kinematic inboard point disagrees with the CAD diff row');
end

function testCvLimitIsAHardConstraint(tc)
out = runOn(tc, 'MR002G', struct());          % 19.6 deg plan angle > 12
g = tc.TestData.def.gate(out);
tc.verifyFalse(g.pass); tc.verifyFalse(g.metrics.cvOk);
tc.verifyTrue(any(contains(g.warnings, 'half shaft outside the CV limits')));
out = runOn(tc, 'MR002G', struct('cv', struct('articulationMax_deg', 90, 'plungeMax_mm', 1e3)));
tc.verifyTrue(tc.TestData.def.gate(out).metrics.cvOk);
end

function testOptimizeNeedsTheSurface(tc)
tc.verifyError(@() runOn(tc, 'MR002G', struct('mode', 'optimize', 'surfaceFile', 'no_such_surface.mat')), ...
    'MRSolve:layoutMass:surface');
tc.verifyError(@() runOn(tc, 'MR002G', struct('mode', 'search')), 'MRSolve:layoutMass:mode');
end
