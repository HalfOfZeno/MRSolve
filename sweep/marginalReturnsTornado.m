function T = marginalReturnsTornado(car, results, opts)
%MARGINALRETURNSTORNADO From the tornado's slopes to each bar's knee: runs
% marginalReturns on the top-k parameters of a carSensitivity result (or on
% a list of registry paths) and tabulates where each one's returns die
% (24 Oct 2026).
%
%   T = marginalReturnsTornado(car, results)        results = carSensitivity output
%   T = marginalReturnsTornado(car, {'path1', 'path2'}, opts)
%     opts.k        how many of the top bars to follow (default 5)
%     opts.*        everything marginalReturns takes (n, metric, bench, kneeFrac,
%                   plateauPts, monteCarlo, tyreBox, costPerUnit ...); the
%                   'Points' benchmark is computed ONCE here and shared
%   T: table with path, impact (the tornado's |dt| in s, NaN for a path list),
%      knee, plateau, gainToKnee, gainBeyondKnee, direction (+ label, units,
%      current); T.Properties.UserData.results holds the full marginalReturns
%      structs in row order.
%
% The tornado says which parameters move the lap most at the CURRENT design;
% this says, for each of them, how far it is worth pushing before the next
% unit buys nothing.
if nargin < 3 || isempty(opts), opts = struct(); end
k = getfield_or(opts, 'k', 5);
prog = getfield_or(opts, 'progress', @(f, m) []);
if isstruct(results)
    paths = {results.path};
    if isfield(results, 'impact'), impact = [results.impact]; else, impact = nan(1, numel(paths)); end
    [~, order] = sort(impact, 'descend', 'MissingPlacement', 'last');
    paths = paths(order); impact = impact(order);
else
    paths = cellstr(string(results)); paths = paths(:)';
    impact = nan(1, numel(paths));
end
nk = min(k, numel(paths));
paths = paths(1:nk); impact = impact(1:nk);
mo = opts;
if isfield(mo, 'k'), mo = rmfield(mo, 'k'); end
if isfield(mo, 'progress'), mo = rmfield(mo, 'progress'); end
metric = getfield_or(mo, 'metric', 'Points');
if ~isa(metric, 'function_handle') && strcmpi(char(metric), 'points') && isempty(getfield_or(mo, 'bench', []))
    prog(0, 'Benchmark (benchFromCar)');
    mo.bench = benchFromCar(car);
end
rows = cell(nk, 10); Rs = cell(1, nk);
for i = 1:nk
    mo.progress = @(f, m) prog((i - 1 + f) / nk, sprintf('%s: %s', paths{i}, m));
    R = marginalReturns(car, paths{i}, getfield_or(mo, 'range', []), mo);
    Rs{i} = R;
    rows(i, :) = {paths{i}, impact(i), R.knee, R.plateau, R.gainToKnee, R.gainBeyondKnee, R.direction, R.label, R.units, R.current.value};
end
T = cell2table(rows, 'VariableNames', {'path', 'impact', 'knee', 'plateau', 'gainToKnee', 'gainBeyondKnee', 'direction', 'label', 'units', 'current'});
T.path = string(T.path); T.direction = string(T.direction); T.label = string(T.label); T.units = string(T.units);
T.Properties.UserData = struct('results', {Rs}, 'metric', metric);
prog(1, 'Done');
end
