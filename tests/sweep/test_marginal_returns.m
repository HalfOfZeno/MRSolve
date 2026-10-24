function tests = test_marginal_returns
%TEST_MARGINAL_RETURNS Chassis torsional compliance in LLTD_front
% (vd/chassisComplianceLLTD.m, carDerive) and the diminishing-returns tools
% (sweep/marginalReturns.m, marginalReturnsTornado.m,
% opt/ranked/marginalReturnsRanked.m, viz/app/vizMarginalReturns.m), 24 Oct 2026.
tests = functiontests(localfunctions);
end

function f = cheapMetric()
% a synthetic saturating metric of the chassis stiffness: 10 (1 - exp(-Kc / 800))
f = @(car, eo) 10 * (1 - exp(-getNested(car, 'chassis.torsionalStiffness_NmPerDeg') / 800));
end

function testChassisComplianceLimits(testCase)
Kf = 600; Kr = 400; a_f = 0.47;
[L, info] = chassisComplianceLLTD(Kf, Kr, inf, a_f);
verifyEqual(testCase, L, Kf / (Kf + Kr), 'AbsTol', 1e-12);
verifyEqual(testCase, info.twist, 0, 'AbsTol', 1e-15);
verifyEqual(testCase, info.LLTD_rigid, 0.6, 'AbsTol', 1e-12);
[L0, info0] = chassisComplianceLLTD(Kf, Kr, 0, a_f);
verifyEqual(testCase, L0, a_f, 'AbsTol', 1e-12);
verifyTrue(testCase, all(isfinite([info0.phi_f, info0.phi_r, info0.twist])));
Kc = logspace(1, 5, 25);
Lk = chassisComplianceLLTD(Kf, Kr, Kc, a_f);
verifyTrue(testCase, all(isfinite(Lk)));
verifyTrue(testCase, all(diff(Lk) > 0));                                  % monotone from a_f toward Kf/(Kf+Kr)
verifyTrue(testCase, all(Lk > a_f) && all(Lk < Kf / (Kf + Kr)));
% equilibrium: Kf phi_f + Kr phi_r = 1 per unit moment, and the sprung-mass
% split is recovered when the frame is gone
[~, i1] = chassisComplianceLLTD(Kf, Kr, 1200, a_f);
verifyEqual(testCase, Kf * i1.phi_f + Kr * i1.phi_r, 1, 'AbsTol', 1e-12);
verifyGreaterThan(testCase, abs(i1.twist), 0);                              % a finite frame twists (here the softer rear end rolls more)
verifyEqual(testCase, i1.twist, i1.phi_f - i1.phi_r, 'AbsTol', 1e-15);
end

function testDefaultCarUnchangedAndSoftFrameMovesBalance(testCase)
car = carDerive(carDefault());
verifyTrue(testCase, isinf(car.chassis.torsionalStiffness_NmPerDeg));
d = car.derived;
verifyEqual(testCase, d.LLTD_front, d.LLTD_front_rigid);                   % inf: byte-identical to the rigid value
verifyEqual(testCase, d.LLTD_front, d.KphiFront_NmPerDeg / (d.KphiFront_NmPerDeg + d.KphiRear_NmPerDeg), 'AbsTol', 1e-12);
car2 = carDefault(); car2.chassis.torsionalStiffness_NmPerDeg = 1200;
car2 = carDerive(car2);
verifyNotEqual(testCase, car2.derived.key, d.key);                          % the stiffness is in the cache key
d2 = car2.derived;
P = massProperties(car2);
a_f = 1 - P.sprungCg_mm(1) / (1000 * car2.geometry.wheelbase_m);
verifyEqual(testCase, d2.LLTD_front_rigid, d.LLTD_front_rigid, 'AbsTol', 1e-12);   % the springs / bars did not change
verifyLessThan(testCase, abs(d2.LLTD_front - a_f), abs(d.LLTD_front - a_f));        % pulled toward the sprung-mass split
verifyEqual(testCase, d2.chassisCompliance.a_f, a_f, 'AbsTol', 1e-12);
verifyEqual(testCase, d2.chassisCompliance.Kc_NmPerDeg, 1200);
% the corrected split reaches the lap sim
veh = build_vehicle(car2);
verifyEqual(testCase, veh.LLTD_front, d2.LLTD_front, 'AbsTol', 1e-12);
end

function testMarginalReturnsSyntheticKnee(testCase)
car = carDefault();
R = marginalReturns(car, 'chassis.torsionalStiffness_NmPerDeg', [200 6000], struct('n', 15, 'metric', cheapMetric()));
verifyEqual(testCase, numel(R.values), 15);
verifyEqual(testCase, R.metric, 10 * (1 - exp(-R.values / 800)), 'AbsTol', 1e-12);
verifyEqual(testCase, R.direction, 'higher is better');
verifyTrue(testCase, isfinite(R.knee) && R.knee >= 1500 && R.knee <= 4000);
verifyTrue(testCase, isfinite(R.plateau) && R.plateau > R.knee);
verifyGreaterThan(testCase, R.gainToKnee, R.gainBeyondKnee);
verifyEqual(testCase, R.gainToKnee + R.gainBeyondKnee, R.gainTotal, 'AbsTol', 1e-9);
verifyGreaterThan(testCase, R.peakMarginal, 0);
verifyTrue(testCase, all(R.marginalGain >= 0));
verifyTrue(testCase, iscellstr(R.lines) && numel(R.lines) >= 3);
verifyFalse(testCase, isfield(R, 'pointsPerCost'));
% costing: kg per N m/deg
Rc = marginalReturns(car, 'chassis.torsionalStiffness_NmPerDeg', [200 6000], ...
    struct('n', 15, 'metric', cheapMetric(), 'costPerUnit', 0.002, 'costName', 'kg', 'minPointsPerCost', 0.5));
verifyTrue(testCase, all(isfield(Rc, {'pointsPerCost', 'breakEven', 'costToKnee', 'costName'})));
verifyEqual(testCase, numel(Rc.pointsPerCost), 15);
verifyTrue(testCase, isfinite(Rc.breakEven) && Rc.breakEven > 200 && Rc.breakEven < 6000);
verifyTrue(testCase, any(contains(Rc.lines, 'break-even')));
% registry default range and a 'lower is better' direction
g = cheapMetric();
Rl = marginalReturns(car, 'chassis.torsionalStiffness_NmPerDeg', [], struct('n', 7, 'metric', @(c, eo) 20 - g(c, eo)));
verifyEqual(testCase, Rl.values([1 end]), [200 6000]);
verifyEqual(testCase, Rl.direction, 'lower is better');
verifyTrue(testCase, all(Rl.marginalGain >= 0));
end

function testMarginalReturnsTornadoTwoPaths(testCase)
car = carDefault();
f = @(c, eo) 10 * (1 - exp(-getNested(c, 'chassis.torsionalStiffness_NmPerDeg') / 800)) - 0.01 * c.mass.driver_kg;
T = marginalReturnsTornado(car, {'chassis.torsionalStiffness_NmPerDeg', 'mass.driver_kg'}, struct('metric', f, 'n', 5));
verifyEqual(testCase, height(T), 2);
verifyTrue(testCase, all(ismember({'path', 'impact', 'knee', 'plateau', 'gainToKnee', 'gainBeyondKnee', 'direction'}, T.Properties.VariableNames)));
verifyEqual(testCase, T.direction(1), "higher is better");
verifyEqual(testCase, T.direction(2), "lower is better");
verifyTrue(testCase, all(isnan(T.impact)));                                   % a path list carries no tornado impact
% a carSensitivity-shaped struct array is accepted and ordered by impact
S = struct('path', {'mass.driver_kg', 'chassis.torsionalStiffness_NmPerDeg'}, 'impact', {0.1, 0.5});
T2 = marginalReturnsTornado(car, S, struct('metric', f, 'n', 5, 'k', 1));
verifyEqual(testCase, height(T2), 1);
verifyEqual(testCase, T2.path(1), "chassis.torsionalStiffness_NmPerDeg");
end

function testMarginalReturnsRankedFromSyntheticRanking(testCase)
car = carDefault();
% no ranking on disk: the kinematicTargets bands with a note
T0 = marginalReturnsRanked(car, 'front', struct('rankingFile', ''));
verifyGreaterThan(testCase, height(T0), 3);
verifyTrue(testCase, all(contains(T0.note, 'no ranking study')));
verifyTrue(testCase, all(isnan(T0.recommendedTol)));
% a synthetic ranking: the roll-centre height points curve is a parabola
% peaked at 40 mm (P = 10 - 0.002 d_mm^2), roll camber a straight line
vals = linspace(0, 0.075, 61)';          % 1.25 mm grid: the knee is read off the sweep grid, so it must be finer than the 4 mm expected
Prc = 10 - 2000 * (vals - 0.04).^2;
Pcam = 20 - 20 * (linspace(0.3, 0.9, 16)' - 0.3);
mk = @(v, p) table(v, v, p, p, [p p p], 'VariableNames', {'Value', 'BestLLTD', 'Points', 'PointsFixedLLTD', 'PointsPerEvent'});
flat = mk(linspace(0, 1, 16)', 5 * ones(16, 1));
Q = {'LLTD', 'Roll gradient', 'Roll camber front', 'Roll camber rear', 'RC front', 'RC rear'}';
F = {'LLTD_front', 'roll_gradient_deg_per_g', 'roll_camber_coeff_front', 'roll_camber_coeff_rear', 'roll_center_height_front_m', 'roll_center_height_rear_m'}';
sw = {flat; flat; mk(linspace(0.3, 0.9, 16)', Pcam); mk(linspace(0.3, 0.9, 16)', Pcam); mk(vals, Prc); mk(vals, Prc)};
ranking = table(Q, F, [0.55; 1; 0.3; 0.3; 0.04; 0.04], [0; 0; 12; 12; 3.2; 3.2], zeros(6, 1), zeros(6, 1), zeros(6, 1), zeros(6, 1), sw, ...
    'VariableNames', {'Quantity', 'LTSField', 'Optimum', 'PointsAtStake', 'Skidpad', 'Autocross', 'Endurance', 'PointsAtStakeFixedLLTD', 'Sweep'});
file = [tempname '.mat'];
save(file, 'ranking');
T = marginalReturnsRanked(car, 'front', struct('rankingFile', file, 'kneeFrac', 0.10));
rc = T(T.metric == "rcHeight", :);
verifyEqual(testCase, height(rc), 1);
verifyEqual(testCase, rc.optimum, 40, 'AbsTol', 0.5);                       % mm
% dP/dd = 0.004 d (points / mm): peak 0.16 at d = -40, so 10 % of it is reached at d = 4 mm
verifyEqual(testCase, rc.recommendedTol, 4, 'AbsTol', 0.6);
verifyEqual(testCase, rc.pointsWithinTol, 0.002 * rc.recommendedTol^2, 'AbsTol', 0.025);   % the parabola read off a 5 mm sweep grid
cam = T(T.metric == "rollCamber", :);
verifyTrue(testCase, isfinite(cam.recommendedTol));                          % a straight line: constant slope, no flat top
verifyTrue(testCase, all(isnan(T.recommendedTol(T.metric == "bumpSteer"))));
end

function testVizMarginalReturnsDraws(testCase)
car = carDefault();
R = marginalReturns(car, 'chassis.torsionalStiffness_NmPerDeg', [200 6000], struct('n', 9, 'metric', cheapMetric(), 'costPerUnit', 0.002, 'costName', 'kg', 'minPointsPerCost', 0.5));
% dress it with a fake course band and tyre-box curves so every layer draws
R.band = struct('mean', R.metric + 1, 'sd', 0.3 * ones(size(R.metric)), 'n', 3, 'perCourse', repmat(R.metric', 1, 3));
R.kneePerCourse = [2000 2300 2600]; R.kneeSpread = [2000 2600]; R.kneeMeanCourse = 2300;
R.metricGripLo = 0.9 * R.metric; R.metricGripHi = 1.1 * R.metric; R.lambdaMu = [0.85 1.08];
R.kneeGripLo = 2000; R.kneeGripHi = 2200;
fig = figure('Visible', 'off');
cleanup = onCleanup(@() close(fig));
ax = axes(fig);
H = vizMarginalReturns(ax, R);
verifyTrue(testCase, isgraphics(H.line) && isgraphics(H.knee) && isgraphics(H.plateau));
verifyTrue(testCase, isgraphics(H.band) && isgraphics(H.gripLo) && isgraphics(H.gripHi) && isgraphics(H.kneeSpread));
% and the bare result (no band, no grip) on a fresh axes
ax2 = axes(figure('Visible', 'off'));
cleanup2 = onCleanup(@() close(ancestor(ax2, 'figure')));
R2 = rmfield(R, {'band', 'kneePerCourse', 'kneeSpread', 'kneeMeanCourse', 'metricGripLo', 'metricGripHi', 'lambdaMu', 'kneeGripLo', 'kneeGripHi'});
H2 = vizMarginalReturns(ax2, R2);
verifyTrue(testCase, isgraphics(H2.line) && isempty(H2.band));
end

function testMarginalReturnsOneShortLapSim(testCase)
% the only lap-sim call of this file: three Skidpad runs over the driver mass
car = carDefault();
R = marginalReturns(car, 'mass.driver_kg', [60 90], struct('n', 3, 'metric', 'Skidpad', 'V_grid', 0:1:45));
verifyEqual(testCase, R.metricName, 'Skidpad');
verifyTrue(testCase, all(isfinite(R.metric)) && all(diff(R.metric) > 0));     % heavier -> slower
verifyEqual(testCase, R.direction, 'lower is better');
verifyEqual(testCase, R.sense, -1);
verifyTrue(testCase, all(R.marginalGain >= 0));
end
