function tests = test_generateRuleTrack_fs2027
%TEST_GENERATERULETRACK_FS2027 The FS 2027 recalibration of the rule-course
% generator (8 Nov 2026): every generated course inside the FS 2027 D 6.1 /
% D 7.1 / D 1.1.10 limits (straights <= 80 m, minimum turning diameter 9 m,
% width >= 3 m, slalom spacing bands, length bands), hairpin turnarounds
% present, <= 2 slaloms, deterministic per seed, the calibration modes, the
% statistics port (trackFeatureStats / trackSpeedProxy) on a course whose
% answer is known, and the FSAE-legacy ruleset still running.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
seeds = 1:20;
for ev = {'autocross', 'endurance'}
    c = cell(1, numel(seeds));
    for k = 1:numel(seeds), c{k} = generateRuleTrack(ev{1}, struct('seed', seeds(k))); end
    testCase.TestData.(ev{1}) = c;
end
end

function testEveryCourseMeetsFS2027Limits(testCase)
for ev = {'autocross', 'endurance'}
    trs = testCase.TestData.(ev{1});
    for k = 1:numel(trs)
        t = trs{k}; T = t.features; R = t.rules_bands; id = sprintf('%s course %d', ev{1}, k);
        verifyEqual(testCase, R.ruleset, 'FS2027', id);
        verifyTrue(testCase, t.rules.allPass, sprintf('%s: failing %s', id, strjoin(T.type(~T.pass)', ',')));
        % straights <= 80 m (D 6.1 / D 7.1): measured on the mesh - every run
        % of zero-curvature nodes, the closed loop's wrap-around included
        verifyLessThanOrEqual(testCase, longestZeroRun(t), 80 + getfield_or(t, 'timing_start_s', 0) + 1e-6, id);   % + the 0.3 m staging piece
        verifyTrue(testCase, all(T.value(strcmp(T.type, 'straight')) <= 80 + 1e-9), id);
        % minimum turning diameter 9 m (D 1.1.10): 2 R + w on every node and every row
        verifyGreaterThanOrEqual(testCase, 2 / max(abs(t.kappa)) + t.width, 9 - 1e-9, id);
        arcs = ismember(T.type, {'turn', 'decreasing', 'hairpin', 'chicane'});
        verifyTrue(testCase, all(T.value(arcs) >= 9 - 1e-9), id);
        verifyTrue(testCase, all(2 * T.radius_m(~isnan(T.radius_m)) + t.width >= 9 - 1e-9), id);
        % width >= 3 m
        verifyGreaterThanOrEqual(testCase, t.width, 3.0, id);
        % slalom spacing bands: 7.5-12 m (D 6.1), 9-15 m (D 7.1)
        band = [7.5 12.0]; if strcmp(ev{1}, 'endurance'), band = [9.0 15.0]; end
        sl = T.value(strcmp(T.type, 'slalom'));
        verifyTrue(testCase, all(sl >= band(1) - 1e-9 & sl <= band(2) + 1e-9), id);
        % length bands: autocross < 1.5 km (and within 30 % of the 800 m
        % target), endurance lap ~1 km (within 30 %)
        L = t.length - getfield_or(t, 'timing_start_s', 0);
        if strcmp(ev{1}, 'autocross')
            verifyLessThan(testCase, L, 1500, id); verifyLessThanOrEqual(testCase, abs(L / 800 - 1), 0.3, id);
            verifyFalse(testCase, t.closed); verifyEqual(testCase, t.timing_start_s, 0.3);
        else
            verifyLessThanOrEqual(testCase, abs(L / 1000 - 1), 0.3, id);
            verifyTrue(testCase, t.closed); verifyLessThan(testCase, t.closure_gap_m, 0.05, id);
            verifyLessThan(testCase, abs(t.closure_heading_error_deg), 0.01, id);
        end
        % the feature rows tile the course
        verifyEqual(testCase, T.s0(1), getfield_or(t, 'timing_start_s', 0), 'AbsTol', 1e-9);
        verifyEqual(testCase, T.s1(end-1), t.length, 'AbsTol', 1e-6);
        verifyTrue(testCase, all(abs(T.s0(2:end-1) - T.s1(1:end-2)) < 1e-6), id);
        % the course-level checks agree
        P = t.rules.fs2027.pass; verifyTrue(testCase, P.straights && P.turningDiameter && P.width && P.slaloms && P.length, id);
    end
end
end

function testHairpinsPresent(testCase)
for ev = {'autocross', 'endurance'}
    trs = testCase.TestData.(ev{1}); perKm = zeros(1, numel(trs));
    for k = 1:numel(trs)
        T = trs{k}.features; h = strcmp(T.type, 'hairpin');
        verifyGreaterThanOrEqual(testCase, nnz(h), 1, sprintf('%s course %d has no hairpin', ev{1}, k));
        verifyTrue(testCase, all(T.turn_deg(h) >= 155 - 1e-6 & T.turn_deg(h) <= 205 + 1e-6));     % turnarounds, not 140 deg corners
        perKm(k) = 1000 * nnz(h) / T.value(end);
    end
    % real courses: 5-11 / km (AX), 1-5 / km (END) at p10-p90 (NOTES.md)
    if strcmp(ev{1}, 'autocross'), lim = [3 12]; else, lim = [1.5 7]; end
    verifyGreaterThanOrEqual(testCase, mean(perKm), lim(1)); verifyLessThanOrEqual(testCase, mean(perKm), lim(2));
end
end

function testAtMostTwoSlaloms(testCase)
nAll = [];
for ev = {'autocross', 'endurance'}
    trs = testCase.TestData.(ev{1});
    for k = 1:numel(trs)
        n = nnz(strcmp(trs{k}.features.type, 'slalom'));
        verifyLessThanOrEqual(testCase, n, 2, sprintf('%s course %d: %d slaloms', ev{1}, k, n));
        verifyEqual(testCase, trs{k}.rules.fs2027.nSlaloms, n);
        nAll(end+1) = n; %#ok<AGROW>
    end
end
verifyGreaterThan(testCase, mean(nAll), 0.3);                % slaloms do appear (real courses: 0-2)
end

function testDeterministicPerSeed(testCase)
rng(12345, 'twister'); before = rand(1, 3); rng(12345, 'twister');
a = generateRuleTrack('autocross', struct('seed', 42)); b = generateRuleTrack('autocross', struct('seed', 42));
verifyEqual(testCase, rand(1, 3), before);                    % the caller's random stream is restored
verifyEqual(testCase, a.x, b.x); verifyEqual(testCase, a.kappa, b.kappa);
verifyEqual(testCase, a.features.value, b.features.value);
c = generateRuleTrack('autocross', struct('seed', 43)); verifyFalse(testCase, isequal(a.kappa, c.kappa));
e1 = generateRuleTrack('endurance', struct('seed', 7)); e2 = generateRuleTrack('endurance', struct('seed', 7));
verifyEqual(testCase, e1.kappa, e2.kappa); verifyEqual(testCase, e1.gen.seedUsed, e2.gen.seedUsed);
% the self-clearance the generator promises
t = testCase.TestData.endurance{5}; P = [t.x(1:5:end)', t.y(1:5:end)']; m = size(P, 1);
D = sqrt((P(:,1) - P(:,1)').^2 + (P(:,2) - P(:,2)').^2); far = abs((1:m)' - (1:m)) >= 6 & abs((1:m)' - (1:m)) <= m - 6;
verifyGreaterThanOrEqual(testCase, min(D(far)), t.width + 1.0);
end

function testNotTunedToTheCarByDefault(testCase)
% FS 2027 has no average-speed band: by default the course does not depend
% on the car (the same seed with and without a vehicle is the same course)
car = carDerive(carDefault(), 'standard'); veh = build_vehicle(car); ggv = build_ggv(veh, 0:1:45);
a = generateRuleTrack('endurance', struct('seed', 3));
b = generateRuleTrack('endurance', struct('seed', 3, 'veh', veh, 'ggv', ggv));
verifyEqual(testCase, a.kappa, b.kappa);
verifyEqual(testCase, b.gen.calibrateMode, 'none');
verifyTrue(testCase, isfinite(b.avgSpeed_kmh) && b.avgSpeed_kmh > 20 && b.avgSpeed_kmh < 100);
end

function testProxyCalibrationMovesTowardsTheTarget(testCase)
for sd = [4 9]
    t0 = generateRuleTrack('endurance', struct('seed', sd));
    t1 = generateRuleTrack('endurance', struct('seed', sd, 'calibrate', 'proxyB'));
    verifyEqual(testCase, t1.gen.calibrateMode, 'proxyB');
    vt = t1.gen.speedTargetUsed; p = t1.rules_bands.proxyB_mps;
    verifyGreaterThan(testCase, vt, p(1) - (p(2) - p(1)) / 4 - 1e-9); verifyLessThan(testCase, vt, p(3) + (p(3) - p(2)) / 4 + 1e-9);
    v0 = trackSpeedProxy(t0).vavgB_mps; v1 = trackSpeedProxy(t1).vavgB_mps;
    verifyLessThanOrEqual(testCase, abs(v1 - vt), abs(v0 - vt) + 1e-9);
    verifyTrue(testCase, t1.rules.allPass);
end
verifyError(testCase, @() generateRuleTrack('autocross', struct('seed', 1, 'calibrate', 'car')), 'generateRuleTrack:calibrate');
end

function testStatisticsPortOnAKnownCourse(testCase)
% a stadium: two 50 m straights, two 180 deg R 10 m hairpins (closed)
tr = build_track({{'straight', 50}, {'corner', 10, 180}, {'straight', 50}, {'corner', 10, 180}}, 1.0, true);
st = trackFeatureStats(tr);
L = 100 + 20 * pi;
verifyEqual(testCase, st.length_m, L, 'RelTol', 1e-12);
verifyEqual(testCase, st.pct_straight, 100 * 100 / L, 'AbsTol', 1.5);       % mesh nodes at the arc ends
verifyEqual(testCase, st.n_corners, 2); verifyEqual(testCase, st.n_hairpins, 2);
verifyEqual(testCase, st.R_p50_m, 10, 'RelTol', 0.02);
verifyEqual(testCase, st.longest_straight_m, 50, 'AbsTol', 1.5);
verifyEqual(testCase, st.total_abs_turn_deg_per_km, 360 * 1000 / L, 'RelTol', 1e-6);
P = trackSpeedProxy(tr);
verifyLessThanOrEqual(testCase, P.vminB_mps, sqrt(1.6 * 9.81 * 10) + 1e-6);     % mu g R at the hairpin apex
verifyLessThan(testCase, P.vavgB_mps, P.vavgA_mps);
end

function testLegacyRulesetStillRuns(testCase)
for ev = {'autocross', 'endurance'}
    t = generateRuleTrack(ev{1}, struct('seed', 3, 'ruleset', 'FSAE-legacy'));
    R = t.rules_bands; T = t.features;
    verifyEqual(testCase, R.ruleset, 'FSAE-legacy'); verifyEqual(testCase, t.gen.ruleset, 'FSAE-legacy');
    verifyTrue(testCase, t.rules.allPass);
    verifyEqual(testCase, T.Properties.VariableNames, {'type', 's0', 's1', 'value', 'rule', 'limit', 'pass'});
    verifyTrue(testCase, all(T.value(strcmp(T.type, 'straight')) <= R.straightHairpinMax + 1e-9));
    verifyGreaterThanOrEqual(testCase, t.width, R.widthMin);
    if strcmp(ev{1}, 'autocross'), verifyEqual(testCase, t.width, 3.5); else, verifyEqual(testCase, t.width, 4.5); end
end
a = generateRuleTrack('endurance', struct('seed', 9, 'ruleset', 'FSAE-legacy'));
b = generateRuleTrack('endurance', struct('seed', 9, 'ruleset', 'FSAE-legacy'));
verifyEqual(testCase, a.kappa, b.kappa);
c = generateRuleTrack('endurance', struct('seed', 9));
verifyFalse(testCase, isequal(a.kappa, c.kappa));                % FS2027 is a different course
end

function L = longestZeroRun(t)
% longest run of zero-curvature mesh segments (a straight), wrapping for a
% closed loop
z = abs(t.kappa(:)') < 1e-12; ds = t.ds(:)';
if t.closed && all(z), L = sum(ds); return, end
if t.closed
    k0 = find(~z, 1); z = circshift(z, -(k0 - 1)); ds = circshift(ds, -(k0 - 1));
end
L = 0; run = 0;
for i = 1:numel(z)
    if z(i), run = run + ds(i); L = max(L, run); else, run = 0; end
end
end
