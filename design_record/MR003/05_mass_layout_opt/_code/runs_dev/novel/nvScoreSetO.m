function Rs = nvScoreSetO(cars, labels, ctx, outFile, nWorkers, optsC)
%NVSCORESETO nvScoreSet with per-variant fsScoreCar options (optsC: 1 x n cell of opts structs, e.g. .barBox) and a
% rehash of the workers so a shadow file added to runs/_dev/novel after the pool started is seen (SHADOW, 20 Nov 2026).
if nargin < 5 || isempty(nWorkers), nWorkers = 4; end
n = numel(cars); Rs = cell(1, n); usePar = nWorkers > 1 && n > 1;
if nargin < 6 || isempty(optsC), optsC = repmat({struct()}, 1, n); end
if usePar
    try
        p = gcp('nocreate'); if isempty(p), p = parpool('Processes', min(nWorkers, n)); end
        f = parfevalOnAll(p, @path, 0, path); wait(f);
        f = parfevalOnAll(p, @rehash, 0); wait(f);
        f = parfevalOnAll(p, @clear, 0, 'functions'); wait(f);
        f = parfevalOnAll(p, @which, 1, 'solve_ax_limits'); w = fetchOutputs(f); if ischar(w), w = {w}; end
        fprintf('workers resolve solve_ax_limits to: %s\n', strjoin(unique(cellstr(w)), ' | '));
    catch e
        warning('nvScoreSetO:pool', 'No pool (%s): serial.', e.message); usePar = false;
    end
end
if usePar
    parfor k = 1:n, Rs{k} = scoreOne(cars{k}, ctx, optsC{k}); end
else
    for k = 1:n, Rs{k} = scoreOne(cars{k}, ctx, optsC{k}); end
end
if nargin >= 4 && ~isempty(outFile), save(outFile, 'Rs', 'labels'); end
end

function r = scoreOne(car, ctx, opts)
t0 = tic; r = struct('ok', false, 'err', '');
try
    S = fsScoreCar(car, ctx, 'qss', opts);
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
