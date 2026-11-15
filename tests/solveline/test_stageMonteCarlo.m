function tests = test_stageMonteCarlo
%TEST_STAGEMONTECARLO The pieces of the Monte Carlo evaluate stage (15 Nov 2026): the factor sampler, the design, the
% response surface and its leave-one-out errors, the stage definition and registry row. The full stage (15 x
% fsScoreCar, ~30 min) is run as a solveline job, not here; its gate re-checks the surrogate against real scores.
tests = functiontests(localfunctions);
end

function testTruncnormStaysInsideAndHasTheRightMean(tc)
u = ((1:200000)' - 0.5) / 200000;                      % a stratified uniform: the sample mean converges fast
for d = [struct('dist', 'truncnormal', 'mean', 0.80, 'sd', 0.10, 'lo', 0.60, 'hi', 1.00), ...
         struct('dist', 'truncnormal', 'mean', 0.95, 'sd', 0.05, 'lo', 0.85, 'hi', 1.00)]
    x = truncnormSample(d, u);
    tc.verifyGreaterThanOrEqual(min(x), d.lo); tc.verifyLessThanOrEqual(max(x), d.hi);
    a = (d.lo - d.mean) / d.sd; b = (d.hi - d.mean) / d.sd;
    phi = @(z) exp(-z .^ 2 / 2) / sqrt(2 * pi); Phi = @(z) 0.5 * erfc(-z / sqrt(2));
    mu = d.mean + d.sd * (phi(a) - phi(b)) / (Phi(b) - Phi(a));          % truncated-normal mean, closed form
    tc.verifyEqual(mean(x), mu, 'AbsTol', 1e-5, sprintf('mean of truncnormal(%g, %g) on [%g %g]', d.mean, d.sd, d.lo, d.hi));
end
end

function testTruncnormMedianIsTheMeanWhenSymmetric(tc)
d = struct('dist', 'truncnormal', 'mean', 0.80, 'sd', 0.10, 'lo', 0.60, 'hi', 1.00);
tc.verifyEqual(truncnormSample(d, 0.5), 0.80, 'AbsTol', 1e-12);
end

function testUniform(tc)
d = struct('dist', 'uniform', 'lo', 2, 'hi', 4);
tc.verifyEqual(truncnormSample(d, [0 0.25 1]), [2 2.5 4]);
tc.verifyError(@() truncnormSample(struct('dist', 'lognormal'), 0.5), 'truncnormSample:dist');
end

function testCcfDesign(tc)
n = [3 9 15];
for k = 1:3
    Z = ccfDesign(k);
    tc.verifySize(Z, [n(k) k]);
    tc.verifyTrue(all(ismember(Z(:), [-1 0 1])));
    tc.verifyTrue(any(all(Z == 0, 2)), 'the centre point is in the design');
    tc.verifyEqual(size(unique(Z, 'rows'), 1), n(k), 'no duplicate points');
end
end

function testSurrogateIsExactOnAQuadratic(tc)
Z = ccfDesign(3);
f = @(z) 2 + 0.5 * z(:, 1) - 0.3 * z(:, 2) + 0.1 * z(:, 3) + 0.2 * z(:, 1) .^ 2 - 0.15 * z(:, 1) .* z(:, 3) + 0.05 * z(:, 2) .^ 2;
Y = [f(Z), 3 * f(Z)];
M = quadSurrogate(Z, Y);
tc.verifyEqual(M.p, 10);
tc.verifyLessThan(max(abs(M.loo(:))), 1e-10, 'a quadratic is reproduced even with any point left out');
Zn = [0.3 -0.7 0.2; -1 1 0.5];
tc.verifyEqual(quadSurrogate(M, Zn), [f(Zn), 3 * f(Zn)], 'AbsTol', 1e-12);
end

function testLeaveOneOutEqualsARefit(tc)
% the PRESS shortcut e_i / (1 - h_ii) against literally refitting without row i
Z = ccfDesign(3);
s = RandStream('mt19937ar', 'Seed', 7);
Y = sin(Z(:, 1) * 1.3) + Z(:, 2) .^ 3 + 0.05 * randn(s, size(Z, 1), 1);
M = quadSurrogate(Z, Y);
for i = 1:size(Z, 1)
    keep = setdiff(1:size(Z, 1), i);
    Mi = quadSurrogate(Z(keep, :), Y(keep));
    tc.verifyEqual(M.loo(i), Y(i) - quadSurrogate(Mi, Z(i, :)), 'AbsTol', 1e-10, sprintf('row %d', i));
end
end

function testGpBeatsTheQuadraticOnAKnee(tc)
% a response with a knee (the low-grip balance cliff of 15 Nov in miniature): the GP's leave-one-out error must be
% clearly below the quadratic's, and it must reproduce the data closely
s = RandStream('mt19937ar', 'Seed', 11); Z = 2 * rand(s, 40, 2) - 1;
f = @(z) 500 + 60 * z(:, 1) + 20 * z(:, 2) - 120 * max(0, -0.4 - z(:, 1)) .^ 2 * 4;
Y = f(Z);
Mq = quadSurrogate(Z, Y); Mg = gpSurrogate(Z, Y);
tc.verifyEqual(Mg.kind, 'gp');
tc.verifyLessThan(Mg.rmsLoo, 0.5 * Mq.rmsLoo, sprintf('GP LOO %.3g vs quadratic %.3g', Mg.rmsLoo, Mq.rmsLoo));
Zn = [-0.9 0.1; 0.5 -0.5];
tc.verifyEqual(gpSurrogate(Mg, Zn), f(Zn), 'AbsTol', 3);
end

function testSurrogateRefusesTooFewPoints(tc)
tc.verifyError(@() quadSurrogate([0 0; 1 1], [1; 2]), 'quadSurrogate:design');
M = quadSurrogate(ccfDesign(1), [1; 2; 4]);                 % 3 points, 3 terms: fits, no LOO estimate
tc.verifyTrue(all(isnan(M.loo)));
end

function testDefinitionAndRegistry(tc)
def = stageMonteCarlo();
tc.verifyEqual(def.name, 'monteCarlo');
tc.verifyEmpty(def.needs);
tc.verifyTrue(all(ismember({'nSamples', 'seed', 'factors', 'ctx', 'fidelity'}, def.options)));
R = solvelineStages('evaluate');
r = R(strcmp({R.name}, 'monteCarlo'));
tc.verifyEqual(r.fn, 'stageMonteCarlo');
end

function testViewFromASyntheticOutput(tc)
% the view is a pure reshaping: build it from a hand-made output and check the binned shapes
out = syntheticOut(); N = out.mc.N;
[fn, schema] = stageViews('monteCarlo');
V = fn(out);
tc.verifyEqual(V.schema, schema);
tc.verifyEqual(sum(V.hist.capped.counts), N);
tc.verifyEqual(numel(V.hist.uncapped.edges), 41);
tc.verifyEqual(V.cdf.capped.x(end), max(out.mc.capped));
tc.verifyTrue(issorted(V.cdf.capped.x));
tc.verifyEqual([V.factors.varianceShare], [0.7 0.3]);
tc.verifyEqual(numel(V.design), 3); tc.verifyEqual(V.surrogate.looMaxErr_pts, 0.3);
tc.verifyEqual(V.warnings, {'w1', 'indep'});
end

function testMR002GStatesItsUncertainty(tc)
% the stage samples what the spec says: both distributions are car data, with their sources
c = buildCar('MR002G');
tc.verifyEqual(c.aero.cfdFactorUncertainty.mean, c.aero.cfdFactor);
tc.verifyEqual(c.driver.skillUncertainty.mean, c.driver.skill);
tc.verifyEqual([c.driver.skillUncertainty.lo, c.driver.skillUncertainty.hi], [0.90 1.00]);
tc.verifyEqual([c.tires.gripUncertainty.mean, c.tires.gripUncertainty.lo, c.tires.gripUncertainty.hi], [1 0.85 1.08]);
tc.verifyFalse(c.tires.gripUncertainty.active, 'tyre grip is held at nominal until the TTC data arrive');
end

function testRobustnessVizDraws(tc)
% the Robustness page's plot draws a view headless (the page itself is checked by the desktop app test)
[fn, ~] = stageViews('monteCarlo'); V = fn(syntheticOut());
f = figure('Visible', 'off'); c = onCleanup(@() close(f));
h = vizScoreDistribution(axes(f), V, struct('compare', V));
tc.verifyNumElements(h.q, 3);
tc.verifyTrue(isgraphics(h.nom) && isgraphics(h.B));
end

function out = syntheticOut()
s = RandStream('mt19937ar', 'Seed', 3); N = 2000;
F = struct('name', {'a', 'b'}, 'path', {'x.a', 'x.b'}, 'mode', {'set', 'scale'}, 'dist', {'truncnormal', 'uniform'}, ...
    'mean', {1, 2}, 'sd', {0.1, NaN}, 'lo', {0.8, 1}, 'hi', {1.2, 3}, 'source', {'s1', 's2'});
st = struct('mean', 1, 'sd', 1, 'P10', 0, 'P50', 1, 'P90', 2, 'nominal', 1, 'nominalSurrogate', 1);
out = struct('specId', 'T', 'specHash', 'h', 'fidelity', 'qss', 'ctx', struct('name', 'c', 'hash', 'k'), 'design', 'd', ...
    'factors', F, 'varianceShare', [0.7 0.3], 'stats', struct('uncapped', st, 'capped', st), ...
    'mc', struct('N', N, 'seed', 3, 'uncapped', 500 + 20 * randn(s, N, 1), 'capped', min(575, 500 + 20 * randn(s, N, 1))), ...
    'points', struct('uncapped', [1; 2; 3], 'capped', [1; 2; 3], 'bars', ones(3, 2), 'boundActive', false(3, 1)), ...
    'X', [0.8 1; 1 2; 1.2 3], 'loo', struct('uncappedErr_pts', [0.1; -0.2; 0.3], 'cappedErr_pts', [0; 0; 0]), ...
    'surrogate', struct('rmsLoo', [0.01 0.02]), 'responses', struct('names', {{'accel_s', 'skidpad_s'}}), ...
    'factorWarnings', {{'w1'}}, 'independence', 'indep');
end
