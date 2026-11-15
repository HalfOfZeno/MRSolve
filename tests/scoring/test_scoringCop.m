function tests = test_scoringCop
%TEST_SCORINGCOP The aero-balance convention of a scoring context (L-S5-aeroCop, 15 Nov 2026): contexts built before it
% (no aeroCop field) and 'staticWeight' leave the balance at the static weight fraction; 'car' scores the car's own CoP;
% the legacy source refuses 'car'.
tests = functiontests(localfunctions);
end

function testDefaultIsTheStaticWeight(tc)
c = struct('aero', struct('CoP_front_frac', 0.35));
[cop, src] = scoringCop(c, struct('aeroConfig', 'full'));
tc.verifyEmpty(cop); tc.verifyEqual(src, 'staticWeight');
[cop, src] = scoringCop(c, struct('aeroCop', 'staticWeight'));
tc.verifyEmpty(cop); tc.verifyEqual(src, 'staticWeight');
end

function testCarModeScoresTheCarsCop(tc)
[cop, src] = scoringCop(struct('aero', struct('CoP_front_frac', 0.35)), struct('aeroCop', 'car'));
tc.verifyEqual(cop, 0.35); tc.verifyEqual(src, 'car');
[cop, src] = scoringCop(struct('aero', struct('CoP_front_frac', NaN)), struct('aeroCop', 'car'));
tc.verifyEmpty(cop, 'no finite CoP: fall back to the static weight'); tc.verifyEqual(src, 'staticWeight');
tc.verifyError(@() scoringCop(struct(), struct('aeroCop', 'moving')), 'scoringCop:mode');
end

function testCarModeReachesTheScoredCar(tc)
% aeroConfig with the convention's CoP: the scored car carries the spec's balance, not its weight fraction
car = buildCar('MR002G');
cop = scoringCop(car, struct('aeroCop', 'car'));
c = aeroConfig(car, 'full', struct('cop', cop));
tc.verifyEqual(c.aero.CoP_front_frac, car.aero.CoP_front_frac);
c0 = aeroConfig(car, 'full');
tc.verifyEqual(c0.aero.CoP_front_frac, massProperties(c0).frontFraction, 'AbsTol', 1e-12);
end

function testLegacySourceRefusesCarCop(tc)
tc.verifyError(@() buildScoringContext(struct('TminSource', 'legacy-FSG26-scaled', 'aeroCop', 'car')), ...
    'buildScoringContext:aeroCop');
tc.verifyError(@() buildScoringContext(struct('aeroCop', 'moving')), 'buildScoringContext:aeroCop');
end

function testSavedV2bScoresTheCarsCop(tc)
f = fullfile(suiteRoot(), 'data', 'scoring', 'FS2027_ctx_v2b.mat');
tc.assumeTrue(isfile(f), 'FS2027_ctx_v2b not built yet');
L = load(f, 'ctx');
tc.verifyEqual(L.ctx.scoringCar.aeroCop, 'car');
tc.verifyEqual(scoringContextHash(L.ctx), L.ctx.hash);
V2 = load(fullfile(suiteRoot(), 'data', 'scoring', 'FS2027_ctx_v2.mat'), 'ctx');
tc.verifyFalse(isfield(V2.ctx.scoringCar, 'aeroCop'), 'v2 keeps the old convention');
tc.verifyEqual(L.ctx.Tmin, V2.ctx.Tmin, 'the reference car keeps the neutral balance: Tmin unchanged');
end
