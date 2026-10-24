function tests = test_racing_line
%TEST_RACING_LINE Optimal driving (24 Oct 2026): the racing line inside the
% lane (lapsim/computeRacingLine.m on track/optimize_racing_line.m), its
% wiring into runEvent (car.sim.racingLine / opts.racingLine), the driver
% skill scale on the GGV (car.driver.skill) and optimalDrivingReport.
%   run_all_tests({'test_racing_line'}, 'rl')
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
car = carDefault();
veh = build_vehicle(car);
ggv = build_ggv(veh, car.sim.V_grid_mps);
testCase.TestData.car = car;
testCase.TestData.veh = veh;
testCase.TestData.ggv = ggv;
% uncalibrated courses (no veh): fast, deterministic per seed
testCase.TestData.autox = generateRuleTrack('autocross', struct('seed', 11));
testCase.TestData.endur = generateRuleTrack('endurance', struct('seed', 12));
end

function testLineStaysInsideTheLane(testCase)
car = testCase.TestData.car; veh = testCase.TestData.veh; ggv = testCase.TestData.ggv;
names = {'autox', 'endur'};
for k = 1:2
    track = testCase.TestData.(names{k});
    [trackRL, info] = computeRacingLine(track, veh, ggv, car.sim.racingLine, struct('n_loops', car.sim.n_loops));
    margin = car.sim.racingLine.margin_m;
    verifyEqual(testCase, info.margin_m, margin, 'AbsTol', 1e-12);
    verifyEqual(testCase, margin, 0.3 + car.geometry.overallWidth_m / 2, 'AbsTol', 1e-12);
    % every node inside the lane minus the margin (the car has a width, the point mass does not)
    verifyLessThanOrEqual(testCase, max(abs(info.offset_m)), track.width / 2 - margin + 1e-6);
    verifyEqual(testCase, numel(trackRL.s), numel(track.s));
    verifyTrue(testCase, all(isfinite(trackRL.kappa)) && all(isfinite(trackRL.ds)) && all(trackRL.ds(1:end-1) > 0));
    verifyEqual(testCase, trackRL.closed, track.closed);
    verifyEqual(testCase, getfield_or(trackRL, 'timing_start_s', 0), getfield_or(track, 'timing_start_s', 0));
    verifyTrue(testCase, isfield(trackRL, 'features') && height(trackRL.features) == height(track.features));
    if track.closed
        % closed tracks stay closed: the plane closure gap of the line is no
        % worse than the centreline's own (build_track closes in curvature,
        % not in the plane) plus half a metre
        verifyLessThan(testCase, trackRL.closure_gap_m, track.closure_gap_m + 0.5);
        verifyEqual(testCase, trackRL.ds(end) > 0, true);
    else
        verifyEqual(testCase, trackRL.ds(end), 0);
        verifyEqual(testCase, info.offset_m(1), 0, 'AbsTol', 1e-9);     % staged on the lane centre
    end
    % never slower than the centreline (the centreline is a feasible line)
    verifyLessThanOrEqual(testCase, info.lapTime_s, info.lapTimeCentreline_s + 1e-9);
    verifyEqual(testCase, info.gain_s, info.lapTimeCentreline_s - info.lapTime_s, 'AbsTol', 1e-9);
    % the line's own lap_sim time is what the info says
    r = lap_sim(trackRL, veh, ggv, car.sim.n_loops);
    verifyEqual(testCase, r.lap_time, info.lapTime_s, 'RelTol', 1e-9);
end
end

function testLineIsStrictlyFasterSomewhere(testCase)
car = testCase.TestData.car; veh = testCase.TestData.veh; ggv = testCase.TestData.ggv;
gains = zeros(1, 2); fell = false(1, 2);
names = {'autox', 'endur'};
for k = 1:2
    [~, info] = computeRacingLine(testCase.TestData.(names{k}), veh, ggv, car.sim.racingLine, struct('n_loops', car.sim.n_loops));
    gains(k) = info.gain_s; fell(k) = info.fellBackToCentreline;
end
verifyTrue(testCase, any(gains > 1e-3), sprintf('racing line gains %.4f / %.4f s - expected a real gain on at least one course', gains));
verifyFalse(testCase, all(fell));
% the cache: the same request is answered without re-solving
t = tic; computeRacingLine(testCase.TestData.autox, veh, ggv, car.sim.racingLine, struct('n_loops', car.sim.n_loops)); dt = toc(t);
verifyLessThan(testCase, dt, 0.5);
end

function testCurvatureMethodAlsoInsideTheLane(testCase)
car = testCase.TestData.car; veh = testCase.TestData.veh; ggv = testCase.TestData.ggv;
rl = car.sim.racingLine; rl.method = 'curvature';
[trackRL, info] = computeRacingLine(testCase.TestData.endur, veh, ggv, rl, struct('n_loops', car.sim.n_loops));
verifyLessThanOrEqual(testCase, max(abs(info.offset_m)), testCase.TestData.endur.width / 2 - rl.margin_m + 1e-6);
verifyEqual(testCase, info.method, 'curvature');
verifyTrue(testCase, trackRL.closed);
end

function testDisabledIsByteIdentical(testCase)
car = testCase.TestData.car; veh = testCase.TestData.veh; ggv = testCase.TestData.ggv;
track = testCase.TestData.autox;
verifyFalse(testCase, logical(car.sim.racingLine.enabled));
o = struct('track', track, 'veh', veh, 'ggv', ggv);
out = runEvent(car, 'Autocross', o);
ref = lap_sim(track, veh, ggv, car.sim.n_loops);
verifyEqual(testCase, out.res.lap_time, ref.lap_time);            % exact: the path is untouched
verifyFalse(testCase, isfield(out.res, 'racingLine'));
verifyFalse(testCase, isfield(out, 'trackCentreline'));
% a car struct without the new fields at all behaves the same (old saved cars)
carOld = rmfield(car, 'driver'); carOld.sim = rmfield(carOld.sim, 'racingLine');
out2 = runEvent(carOld, 'Autocross', o);
verifyEqual(testCase, out2.res.lap_time, ref.lap_time);
% and the GGV is untouched at skill = 1
ggv1 = build_ggv(build_vehicle(car), car.sim.V_grid_mps);
verifyEqual(testCase, ggv1.ay_max, ggv.ay_max);
verifyFalse(testCase, isfield(ggv1, 'driverSkill'));
end

function testEnabledRunsTheLine(testCase)
car = testCase.TestData.car; veh = testCase.TestData.veh; ggv = testCase.TestData.ggv;
track = testCase.TestData.endur;
out = runEvent(car, 'Endurance', struct('track', track, 'veh', veh, 'ggv', ggv, 'racingLine', true));
verifyTrue(testCase, isfield(out.res, 'racingLine'));
rlr = out.res.racingLine;
verifyEqual(testCase, out.res.lap_time, rlr.lapTime_s, 'RelTol', 1e-9);
verifyLessThanOrEqual(testCase, rlr.lapTime_s, rlr.lapTimeCentreline_s + 1e-9);
verifyLessThanOrEqual(testCase, max(abs(rlr.offset_m)), track.width / 2 - rlr.margin_m + 1e-6);
verifyEqual(testCase, numel(rlr.x), numel(track.x));
verifyTrue(testCase, isfield(out, 'trackCentreline'));
verifyEqual(testCase, out.trackCentreline.length, track.length);
% the same through car.sim.racingLine.enabled, and a struct override switches it on too
car2 = car; car2.sim.racingLine.enabled = true;
out2 = runEvent(car2, 'Endurance', struct('track', track, 'veh', veh, 'ggv', ggv));
verifyEqual(testCase, out2.res.lap_time, out.res.lap_time, 'RelTol', 1e-9);
out3 = runEvent(car, 'Endurance', struct('track', track, 'veh', veh, 'ggv', ggv, 'racingLine', struct('method', 'curvature')));
verifyEqual(testCase, out3.res.racingLine.method, 'curvature');
% Skidpad / Acceleration: fixed geometry, skipped with a note, still run
outS = runEvent(car, 'Skidpad', struct('veh', veh, 'ggv', ggv, 'racingLine', true));
verifyTrue(testCase, isfield(outS, 'racingLineNote') && ~isempty(outS.racingLineNote));
verifyFalse(testCase, isfield(outS.res, 'racingLine'));
verifyGreaterThan(testCase, outS.res.lap_time, 3);
end

function testSkillSlowsTheCar(testCase)
car = testCase.TestData.car; ggv = testCase.TestData.ggv;
track = testCase.TestData.autox;
car9 = car; car9.driver.skill = 0.9;
veh9 = build_vehicle(car9);
verifyEqual(testCase, veh9.car.driver.skill, 0.9);
ggv9 = build_ggv(veh9, car.sim.V_grid_mps);
verifyEqual(testCase, ggv9.driverSkill, 0.9);
verifyEqual(testCase, ggv9.ay_max, 0.9 * ggv.ay_max, 'RelTol', 1e-12);
verifyEqual(testCase, ggv9.ax_brake_max, 0.9 * ggv.ax_brake_max, 'RelTol', 1e-12);
verifyEqual(testCase, ggv9.surface.ay_max_pure, 0.9 * ggv.surface.ay_max_pure, 'RelTol', 1e-12);
r1 = lap_sim(track, testCase.TestData.veh, ggv, car.sim.n_loops);
r9 = lap_sim(track, veh9, ggv9, car.sim.n_loops);
verifyGreaterThan(testCase, r9.lap_time, r1.lap_time);
verifyLessThan(testCase, r9.lap_time, 1.15 * r1.lap_time);       % ~1/sqrt(0.9) where grip-limited, less where engine-limited
verifyEqual(testCase, ggv9.ax_accel_max, ggv.ax_accel_max);         % full throttle takes no skill
verifyLessThanOrEqual(testCase, max(abs(r9.lat_g)), max(abs(r1.lat_g)) + 1e-9);
end

function testReportRuns(testCase)
car = testCase.TestData.car; veh = testCase.TestData.veh; ggv = testCase.TestData.ggv;
track = testCase.TestData.autox;
file = fullfile(tempdir, 'fsae_optimal_driving_test.png');
if exist(file, 'file'), delete(file); end
R = optimalDrivingReport(car, track, struct('veh', veh, 'ggv', ggv, 'file', file));
cleanup = onCleanup(@() close(R.fig));
verifyTrue(testCase, isfield(R, 'gain_s') && isfinite(R.gain_s));
verifyGreaterThanOrEqual(testCase, R.gain_s, -1e-9);
verifyTrue(testCase, istable(R.features) && height(R.features) > 0);
verifyTrue(testCase, istable(R.byType) && height(R.byType) > 0);
verifyTrue(testCase, all(isfinite(R.features.gain_s)));
% the features do not overlap: their centreline times cannot exceed the run
verifyLessThanOrEqual(testCase, sum(R.features.timeCentreline_s), R.lapTimeCentreline_s + R.centreline.t_timing_start + 1e-6);
verifyTrue(testCase, iscell(R.lines) && numel(R.lines) >= 3);
verifyTrue(testCase, exist(file, 'file') == 2);
verifyEqual(testCase, numel(R.speed.Vline), numel(R.speed.Vcentre));
delete(file);
end
