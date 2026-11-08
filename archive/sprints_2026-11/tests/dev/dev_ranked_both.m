% dev_ranked_both: the ranked (lexicographic) optimizer on BOTH corners of
% the suite's default car at the real budget (12 starts), from the generic
% seed, then the suite's own assessment of the answer: derived kinematics,
% rules, the four events, the CAD sheet with both sides, the render views
% and the stage charts. Launch with runInBackground('tests/dev/dev_ranked_both.m').
% Results: tests/results/ranked_both.mat, reports/ranked_<date>/
setup;
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', ['ranked_' char(datetime('now', 'Format', 'yyyy-MM-dd_HHmm'))]);
if ~isfolder(out), mkdir(out); end
car = carDerive(carDefault());
t0 = tic;
res = struct();
c = car;
for corner = {'front', 'rear'}
    [c, r] = optimizeCorner(c, corner{1}, struct('method', 'ranked', 'ranked', struct('nStarts', 12, 'rng', 0)));
    res.(corner{1}) = r;
    fprintf('\n%s corner: %s, cost %.3f, rules %s, %.0f s\n', corner{1}, ternaryStr(r.ranked.feasible, 'feasible', 'INFEASIBLE'), r.cost, ternaryStr(r.rules.allPass, 'PASS', 'FAIL'), r.time_s);
    st = [r.ranked.cornerStages, r.ranked.actuationStages];
    for k = 1:numel(st), fprintf('  %2d %-12s %10.4f  err %.4f  tol %g\n', k, st(k).metric, st(k).value, st(k).error, st(k).tol); end
    save(fullfile(root, 'tests', 'results', 'ranked_both.mat'), 'res', 'c');
end
% springs and bars for the ranked motion ratios / roll centres
K = kinematicTargets('front', carToVp(c));
s = rollSetupR(rankedParams(c), [res.front.ranked.actuation.motionRatio, res.rear.ranked.actuation.motionRatio], ...
    [res.front.ranked.metrics.rcHeight, res.rear.ranked.metrics.rcHeight], mean(K.rollShareFront_pct) / 100, c.design.rollGradientTarget_degPerG);
c.setup.springRateFront_Npmm = s.spring(1).springRate; c.setup.springRateRear_Npmm = s.spring(2).springRate;
c.setup.arbFront_NmPerDeg = max(s.arb(1), 0); c.setup.arbRear_NmPerDeg = max(s.arb(2), 0);
c = rmfield(c, 'derived'); c = carDerive(c);
fprintf('\nsetup: springs %d / %d lb/in (%.2f / %.2f Hz), bars %.0f / %.0f N m/deg, roll gradient %.2f deg/g\n', ...
    s.spring(1).springLbIn, s.spring(2).springLbIn, s.spring(1).rideFreq, s.spring(2).rideFreq, max(s.arb(1), 0), max(s.arb(2), 0), s.rollGradient);
res.setup = s; res.car = c;
% the suite's view of the answer
d = c.derived;
fprintf('derived: RC %.1f / %.1f mm, roll camber %.3f / %.3f, LLTD %.3f, trail %.1f / %.1f, kingpin %.0f / %.0f, heave camber %.2f / %.2f, outer lock %.1f deg\n', ...
    1000*d.rcHeightFront_m, 1000*d.rcHeightRear_m, d.rollCamberCoeffFront, d.rollCamberCoeffRear, d.LLTD_front, d.trailFront_mm, d.trailRear_mm, ...
    d.linkageFront.kingpinLengthMm, d.linkageRear.kingpinLengthMm, d.linkageFront.heaveCamberDeg, d.linkageRear.heaveCamberDeg, d.maxSteerOuter_deg);
ev0 = runAllEvents(car); ev1 = runAllEvents(c);
fprintf('events v6 -> ranked: accel %.3f -> %.3f, skidpad %.3f -> %.3f, autocross %.3f -> %.3f, endurance lap %.3f -> %.3f s\n', ...
    ev0.accel.res.lap_time, ev1.accel.res.lap_time, ev0.skidpad.res.lap_time, ev1.skidpad.res.lap_time, ...
    ev0.autocross.res.lap_time, ev1.autocross.res.lap_time, ev0.endurance.res.lap_time, ev1.endurance.res.lap_time);
res.events = struct('v6', ev0.summary, 'ranked', ev1.summary);
rules = checkRules(c); fprintf('rules: %s\n', ternaryStr(rules.allPass, 'PASS', 'FAIL'));
save(fullfile(root, 'tests', 'results', 'ranked_both.mat'), 'res', 'c');
% deliverables
hardpointsToXlsx(c, fullfile(out, 'hardpoints_ranked.xlsx'));
vizRenderViews(c, out, struct('theme', 'light'));
for corner = {'front', 'rear'}
    fig = figure('Visible', 'off', 'Position', [100 100 1400 800], 'Color', 'w');
    vizStages(fig, res.(corner{1}).ranked); exportgraphics(fig, fullfile(out, ['stages_' corner{1} '.png']), 'Resolution', 120); close(fig);
end
fig = figure('Visible', 'off', 'Position', [100 100 1000 600], 'Color', 'w'); vizSteerSweep(axes(fig), c); exportgraphics(fig, fullfile(out, 'steering.png'), 'Resolution', 120); close(fig);
carFile = fullfile(out, 'car_ranked.mat'); save(carFile, 'c');
fprintf('done in %.0f s; outputs in %s\n', toc(t0), out);

function s = ternaryStr(c, a, b)
if c, s = a; else, s = b; end
end
