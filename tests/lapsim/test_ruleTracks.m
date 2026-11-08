function tests = test_ruleTracks
%TEST_RULETRACKS Rule-feature course generation and the Monte Carlo over
% courses (16 Oct 2026): every feature inside its D.11.1.1 / D.12.2.2 band,
% exact closure, no self-approach, the Dubins helper, calibration of the
% average speed to the rule's band for the default car, the ensemble, the
% Monte Carlo with a compared car, and the robust optimizer objective.
% 8 Nov 2026: the FSAE-band tests run the generator with ruleset
% 'FSAE-legacy' (the default is now FS2027, tested in
% tests/track/test_generateRuleTrack_fs2027.m); the ensemble / Monte Carlo
% / robust-objective tests run on the FS2027 default.
tests = functiontests(localfunctions);
end

function s = fixture()
persistent S
if isempty(S)
    S.car = carDerive(carDefault(), 'standard');
    S.veh = build_vehicle(S.car); S.ggv = build_ggv(S.veh, 0:1:45);
end
s = S;
end

function testDubinsClosesByIntegration(testCase)
rng(7);
for k = 1:50
    p0 = [randn * 80, randn * 80, rand * 2 * pi]; p1 = [randn * 80, randn * 80, rand * 2 * pi]; r = 8 + rand * 12;
    [arcs, Ls, ok, which, all] = dubinsCSC(p0, p1, r);
    verifyTrue(testCase, ok); verifyTrue(testCase, any(strcmp(which, {'LSL', 'RSR', 'LSR', 'RSL'})));
    verifyGreaterThanOrEqual(testCase, Ls, 0); verifyTrue(testCase, all(1).length <= all(end).length);
    verifyEqual(testCase, size(arcs), [2 2]);
end
end

function testEveryFeatureInsideItsBand(testCase)
for ev = {'autocross', 'endurance'}
    for sd = 1:10
        t = generateRuleTrack(ev{1}, struct('seed', sd, 'ruleset', 'FSAE-legacy'));
        T = t.features;
        verifyTrue(testCase, t.rules.allPass, sprintf('%s seed %d: %s', ev{1}, sd, strjoin(T.type(~T.pass)', ',')));
        R = t.rules_bands;
        verifyTrue(testCase, all(T.value(strcmp(T.type, 'straight')) <= R.straightHairpinMax + 1e-9));
        verifyTrue(testCase, all(T.value(strcmp(T.type, 'turn')) >= R.turnDia(1) - 1e-9 & T.value(strcmp(T.type, 'turn')) <= R.turnDia(2) + 1e-9));
        verifyTrue(testCase, all(T.value(strcmp(T.type, 'hairpin')) >= R.hairpinOdMin));
        sl = T.value(strcmp(T.type, 'slalom')); verifyTrue(testCase, all(sl >= R.slalom(1) - 1e-9 & sl <= R.slalom(2) + 1e-9));
        verifyTrue(testCase, any(strcmp(T.type, 'hairpin')) && any(strcmp(T.type, 'slalom')) && any(strcmp(T.type, 'turn')));
        verifyGreaterThanOrEqual(testCase, t.width, R.widthMin);
        verifyLessThanOrEqual(testCase, abs(T.value(end) / R.targetLength - 1), 0.3);     % course length row
        verifyLessThanOrEqual(testCase, max(abs(t.kappa)), 1 / 4.0);                       % nothing tighter than a hairpin
        if strcmp(ev{1}, 'endurance')
            verifyTrue(testCase, t.closed); verifyLessThan(testCase, t.closure_gap_m, 0.05); verifyLessThan(testCase, abs(t.closure_heading_error_deg), 0.01);
        else
            verifyFalse(testCase, t.closed); verifyEqual(testCase, t.timing_start_s, 0.3);
            verifyLessThan(testCase, hypot(t.x(end) - t.x(1), t.y(end) - t.y(1)), 30);          % runs the loop back to the start
        end
        % s-ranges tile the course
        verifyEqual(testCase, T.s0(1), getfield_or(t, 'timing_start_s', 0), 'AbsTol', 1e-9);
        verifyEqual(testCase, T.s1(end-1), t.length, 'AbsTol', 1e-6);
        verifyTrue(testCase, all(abs(T.s0(2:end-1) - T.s1(1:end-2)) < 1e-6));
    end
end
end

function testReproducibleAndSelfClearance(testCase)
a = generateRuleTrack('autocross', struct('seed', 42)); b = generateRuleTrack('autocross', struct('seed', 42));
verifyEqual(testCase, a.x, b.x); verifyEqual(testCase, a.kappa, b.kappa);
c = generateRuleTrack('autocross', struct('seed', 43)); verifyFalse(testCase, isequal(a.kappa, c.kappa));
% no two parts of the course more than 30 m apart along it closer than the lane width + 1 m
t = generateRuleTrack('endurance', struct('seed', 5)); P = [t.x(1:5:end)', t.y(1:5:end)']; m = size(P, 1);
D = sqrt((P(:,1) - P(:,1)').^2 + (P(:,2) - P(:,2)').^2); far = abs((1:m)' - (1:m)) >= 6 & abs((1:m)' - (1:m)) <= m - 6;
verifyGreaterThanOrEqual(testCase, min(D(far)), t.width + 1.0);
end

function testSlalomIsZeroNet(testCase)
% a slalom inside a straight returns the car to the straight's line and heading
t = generateRuleTrack('autocross', struct('seed', 3, 'severity', 1, 'ruleset', 'FSAE-legacy'));
checkZeroNet(testCase, t, 'slalom');
% FS2027: the first course of seeds 1..30 that has a slalom, and a chicane
for kind = {'slalom', 'chicane'}
    for sd = 1:30
        t = generateRuleTrack('autocross', struct('seed', sd));
        if any(strcmp(t.features.type, kind{1})), checkZeroNet(testCase, t, kind{1}); break, end
    end
end
end

function checkZeroNet(testCase, t, kind)
T = t.features; k = find(strcmp(T.type, kind), 1); verifyNotEmpty(testCase, k);
i0 = find(t.s >= T.s0(k) - 1e-9, 1); i1 = find(t.s >= T.s1(k) - 1e-9, 1);
h0 = t.heading(i0); h1 = t.heading(i1);
verifyEqual(testCase, mod(h1 - h0 + pi, 2*pi) - pi, 0, 'AbsTol', 1e-6);
d = [t.x(i1) - t.x(i0), t.y(i1) - t.y(i0)]; lateral = abs(-sin(h0) * d(1) + cos(h0) * d(2));
verifyLessThan(testCase, lateral, 0.05);
end

function testCalibrationPutsTheCarInTheBand(testCase)
s = fixture();
for sd = 1:3
    t = generateRuleTrack('autocross', struct('seed', sd, 'veh', s.veh, 'ggv', s.ggv, 'ruleset', 'FSAE-legacy'));
    verifyTrue(testCase, t.avgSpeed_kmh >= 40 && t.avgSpeed_kmh <= 48, sprintf('autocross seed %d: %.1f km/h', sd, t.avgSpeed_kmh));
    t = generateRuleTrack('endurance', struct('seed', sd, 'veh', s.veh, 'ggv', s.ggv, 'ruleset', 'FSAE-legacy'));
    verifyTrue(testCase, t.avgSpeed_kmh >= 48 && t.avgSpeed_kmh <= 57, sprintf('endurance seed %d: %.1f km/h', sd, t.avgSpeed_kmh));
    verifyLessThan(testCase, t.topSpeed_kmh, 120);
end
% severity makes a course slower for the same seed
a = generateRuleTrack('endurance', struct('seed', 9, 'severity', 0, 'ruleset', 'FSAE-legacy')); b = generateRuleTrack('endurance', struct('seed', 9, 'severity', 1, 'ruleset', 'FSAE-legacy'));
ra = lap_sim(a, s.veh, s.ggv, 1); rb = lap_sim(b, s.veh, s.ggv, 1);
verifyLessThan(testCase, ra.lap_time / a.length, rb.lap_time / b.length);       % seconds per metre
end

function testEnsembleAndMonteCarlo(testCase)
s = fixture();
[trs, S] = trackEnsemble('autocross', 3, s.car, struct('seed', 500, 'veh', s.veh, 'ggv', s.ggv));
verifyEqual(testCase, numel(trs), 3); verifyEqual(testCase, height(S), 3); verifyTrue(testCase, all(S.rulesPass));
verifyEqual(testCase, S.seed(:)', 501:503);
c2 = s.car; c2.setup.brakeBiasFront = 0.60;
mc = monteCarloTracks(s.car, struct('n', 3, 'events', {{'Autocross'}}, 'compare', struct('name', 'bias 0.60', 'car', c2), 'tracks', struct('autocross', {trs})));
verifyEqual(testCase, size(mc.autocross.time_s), [2 3]);
verifyEqual(testCase, size(mc.autocross.delta_s), [1 3]);
verifyEqual(testCase, sum(mc.autocross.featureTime(1, :)), 1, 'AbsTol', 1e-6);          % the time is fully attributed
verifyTrue(testCase, all(mc.autocross.points(:) >= 6.5 - 1e-9 & mc.autocross.points(:) <= 125 + 1e-9));
verifyEqual(testCase, sum(mc.autocross.wins), 3);
verifyEqual(testCase, height(mc.summary), 2); verifyTrue(testCase, iscellstr(mc.report) && numel(mc.report) == 2);
fig = figure('Visible', 'off'); cleanup = onCleanup(@() close(fig));
H = vizMonteCarlo(fig, mc); verifyEqual(testCase, numel(H.ax), 4);
end

function testRobustObjective(testCase)
% the setup optimizer scores on the ensemble when opts.tracks is given
s = fixture();
[trs, ~] = trackEnsemble('autocross', 2, s.car, struct('seed', 600, 'veh', s.veh, 'ggv', s.ggv));
o = struct('vars', {{'setup.brakeBiasFront'}}, 'events', {{'Autocross'}}, 'method', 'patternsearch', 'maxEvals', 3, 'stability', 'off', 'snapSprings', false, 'seed', 2, ...
    'tracks', struct('autocross', {trs}));
[~, r] = optimizeSetup(s.car, o);
ggv = build_ggv(s.veh, s.car.sim.V_grid_mps);                                   % the optimizer's own GGV grid
tt = [lap_sim(trs{1}, s.veh, ggv, 1).lap_time, lap_sim(trs{2}, s.veh, ggv, 1).lap_time];
verifyEqual(testCase, r.times0(1), mean(tt), 'AbsTol', 1e-6);
end
