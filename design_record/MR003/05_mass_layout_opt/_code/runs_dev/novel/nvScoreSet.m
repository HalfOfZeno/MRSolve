function Rs = nvScoreSet(cars, labels, ctx, outFile, nWorkers)
%NVSCORESET Score a set of car variants with the suite's one scorer, unchanged: fsScoreCar(car, ctx, 'qss') - the full
% bar search, the MMM calibration at every ctx.Vc speed and every scoring course (SHADOW runs/_dev/novel, 20 Nov 2026).
%   Rs = nvScoreSet(cars, labels, ctx, outFile, nWorkers)   cars / labels: 1 x n cells; results saved to outFile (.mat)
% The variants run on a process pool (the client's path, shadows first, is sent to every worker); nWorkers <= 1 or a
% pool failure = serial. Each result: .ok, .times (s, accel skidpad AX END), .capped / .uncapped / .stretch (+ per
% event), .bars, .ayScale, .ayMMM_g (bar-search speed), .warnings, .sec, .err.
if nargin < 5 || isempty(nWorkers), nWorkers = 4; end
n = numel(cars); Rs = cell(1, n); usePar = nWorkers > 1 && n > 1;
if usePar
    try
        p = gcp('nocreate'); if isempty(p), p = parpool('Processes', min(nWorkers, n)); end
        f = parfevalOnAll(p, @path, 0, path); wait(f);
    catch e
        warning('nvScoreSet:pool', 'No pool (%s): serial.', e.message); usePar = false;
    end
end
if usePar
    parfor k = 1:n, Rs{k} = scoreOne(cars{k}, ctx); end
else
    for k = 1:n, Rs{k} = scoreOne(cars{k}, ctx); end
end
if nargin >= 4 && ~isempty(outFile), save(outFile, 'Rs', 'labels'); end
end

function r = scoreOne(car, ctx)
t0 = tic; r = struct('ok', false, 'err', '');
try
    S = fsScoreCar(car, ctx, 'qss');
    r.ok = true; r.times = S.times(:).'; r.capped = S.pointsCapped.total; r.cappedPer = S.pointsCapped.perEvent;
    r.uncapped = S.pointsUncapped.total; r.uncappedPer = S.pointsUncapped.perEvent;
    r.stretch = S.stretch.pointsCapped.total; r.stretchPer = S.stretch.pointsCapped.perEvent;
    r.stretchUncapped = S.stretch.pointsUncapped.total;
    r.bars = S.bars; r.barsBound = S.barsBoundActive; r.ayScale = S.ayScale; r.ayMMM_g = S.barSearch.ayMMM_g; r.warnings = S.warnings;
    r.timesRaw = S.timesRaw;
catch e
    r.err = getReport(e, 'basic');
end
r.sec = toc(t0);
end
