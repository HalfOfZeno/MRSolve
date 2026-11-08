% dev_fund_corner (5 Nov 2026): FUNDAMENTALS re-solve of one corner (team: "revert the SimSuite to its fundamentals",
% "rerun with the same track width and wheelbase as MR002"). Car = MR002E reference (wheelbase 1550, tracks 1250 / 1210,
% CAD-informed masses) at the MR005-F aero target, with car/applyFundamentals (no per-point frame boxes, suite-default
% pickup standoff, no actuation tube / node constraints, ranked points order). Clearances are post-checks.
% env FUND_AXLE = front | rear, FUND_SEED = generic | car, FUND_NSTARTS (default 10). Writes reports/FUND/solve_<axle>_<seed>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'FUND'); if ~isfolder(out), mkdir(out); end
axle = getenv('FUND_AXLE'); if isempty(axle), axle = 'front'; end
seed = getenv('FUND_SEED'); if isempty(seed), seed = 'generic'; end
ns = str2double(getenv('FUND_NSTARTS')); if isnan(ns), ns = 10; end
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
[car, lg] = applyFundamentals(mr005fAero(carMR002Eref()));
fprintf('FUNDAMENTALS %s solve, seed %s, nStarts %d, wheelbase %.0f, tracks %.0f / %.0f, %s\nremoved: %s\n', axle, seed, ns, ...
    1000 * car.geometry.wheelbase_m, 1000 * car.geometry.trackFront_m, 1000 * car.geometry.trackRear_m, datestr(now), strjoin(lg, '; '));
T = rankedTargets(car, ''); disp({T.(axle).corner.metric; T.(axle).corner.hold});
rp = rankedParams(car, axle); if strcmp(axle, 'front'), hp0 = car.geometry.hpFront; else, hp0 = car.geometry.hpRear; end
c0 = hpToCorner(hp0, rp, axle); d0 = evaluateCornerR(c0, rp); t0 = tic;
[hp, RR] = optimizeCornerRanked(car, axle, struct('seed', seed, 'nStarts', ns, 'stages', 'both', 'rng', 11, 'progress', prog, 'targets', T));
c1 = hpToCorner(hp, rp, axle); [d1, g1] = evaluateCornerR(c1, rp);
fprintf('%s done in %.0f s: feasible %d gMax %.3g\n', upper(axle), toc(t0), RR.feasible, RR.gMax);
fn = fieldnames(d1);
for k = 1:numel(fn)
    if isnumeric(d1.(fn{k})) && isscalar(d1.(fn{k})), fprintf('%-18s seed %10.4f  solved %10.4f\n', fn{k}, d0.(fn{k}), d1.(fn{k})); end
end
da1 = struct(); if isfield(c1, 'rocker'), da1 = evaluateActuationR(c1, rp); fprintf('actuation: MR %.3f prog %.3f\n', da1.motionRatio, da1.progression); end
save(fullfile(out, sprintf('solve_%s_%s.mat', axle, seed)), 'hp', 'RR', 'd0', 'd1', 'g1', 'da1', 'axle', 'seed', 'ns', 'lg');
fprintf('FUND CORNER DONE %s %s %s\n', axle, seed, datestr(now));
