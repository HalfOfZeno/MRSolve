function tests = test_buildCar_MR002G
%TEST_BUILDCAR_MR002G MR002G = MR002F + the first Step 5 corrections (15 Nov 2026), written by tools/specs/makeMR002G.m
% through tools/specs/writeChildSpec.m. The committed spec must equal what its generator produces now (so nobody edits
% the generated file by hand and the corrections stay reviewable as functions), every changed leaf carries its ledger
% id, and the lineage header points at MR002F.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
tc.TestData.g = buildCar('MR002G');
tc.TestData.f = buildCar('MR002F');
[~, tc.TestData.R] = makeMR002G(false);
end

function testLineage(tc)
s = MR002G();
tc.verifyEqual(s.id, 'MR002G'); tc.verifyEqual(s.parent, 'MR002F'); tc.verifyEqual(s.status, 'main');
tc.verifyEqual(tc.TestData.g.meta.spec.parent, 'MR002F');
end

function testSpecEqualsItsGenerator(tc)
% the generated spec and a fresh generator run agree leaf for leaf
g = tc.TestData.g; R = tc.TestData.R;
for i = 1:size(R, 1)
    tc.verifyEqual(getLeaf(g, R{i, 1}), R{i, 2}, sprintf('%s: the committed MR002G.m differs from makeMR002G (regenerate it)', R{i, 1}));
end
D = structLeafDiff(tc.TestData.f, g, struct('ignore', {{'meta'}}));
tc.verifyEqual(numel(D), size(R, 1), 'every leaf that differs from MR002F is one the generator wrote');
end

function testEveryChangeIsALedgerEntry(tc)
s = MR002G(); p = MR002F();
E = s.entries; P = p.entries;
for i = 1:size(E, 1)
    j = find(strcmp(P(:, 1), E{i, 1}), 1);
    if isempty(j) || ~isequal(P{j, 2}, E{i, 2})
        tc.verifyMatches(E{i, 3}, '^L-S5-\w+: ', sprintf('%s: a changed leaf must cite its ledger id', E{i, 1}));
    end
end
end

function testCorrectionsLanded(tc)
g = tc.TestData.g;
tc.verifyEqual(g.aero.cfdFactor, 0.80);
tc.verifyEqual(g.aero.CL, tc.TestData.f.aero.CL, 'the CFD value stays; the factor is applied in aeroMap');
tc.verifyEqual(g.chassis.torsionalStiffness_NmPerDeg, 749);
tc.verifyEqual(g.driver.skill, 0.95);
tc.verifyGreaterThan(g.mass.unsprungPerCorner_kg, 13.5);
tc.verifyEqual(g.mass.total_kg - tc.TestData.f.mass.total_kg, 4.2, 'AbsTol', 0.05, ...
    '+6.6 kg wheel assemblies - 2.4 kg half-shaft outboard halves moved unsprung');
end

function testCfdFactorReachesTheAero(tc)
c = carDerive(tc.TestData.g); v = build_vehicle(c);
[Fd, ~] = aero_converged(v, 20, 0);
tc.verifyEqual(Fd / (0.5 * v.aero.rho_air * 400), 0.80 * tc.TestData.f.aero.CL * tc.TestData.f.aero.A, 'RelTol', 1e-9);
end

function v = getLeaf(s, p)
parts = strsplit(p, '.'); v = s;
for k = 1:numel(parts)
    m = regexp(parts{k}, '^([A-Za-z]\w*)\((\d+)\)$', 'tokens', 'once');
    if isempty(m), v = v.(parts{k}); else, v = v.(m{1})(str2double(m{2})); end
end
end
