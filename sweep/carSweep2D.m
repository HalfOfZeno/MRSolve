function out = carSweep2D(car, pathX, xs, pathY, ys, metric, opts)
%CARSWEEP2D Two-parameter map of a metric: every combination of two car
% parameters (registry paths, hardpoint coordinates included) is run through
% the pipeline and the result is a matrix ready for a contour / surface.
%
%   out = carSweep2D(car, 'setup.arbFront_NmPerDeg', 0:50:300, ...
%                         'setup.springRateRear_Npmm', [35 52.5 70], 'Autocross')
%   out = carSweep2D(car, pathX, xs, pathY, ys, metric, opts)
%     metric : as sweepMetric.m (event name, 'Points', 'Stability', handle)
%     opts   : .progress(frac, msg), .track, .V_grid, .n_loops, .mesh_m,
%              .parallel (parfor over the grid, default false), .bench
%   out.xs, out.ys, out.pathX, out.pathY, out.metric, out.names
%   out.Z          numel(ys) x numel(xs) matrix (for the first / only metric)
%   out.Zall       struct of matrices, one per metric field
%   out.base       metric at the current car (xBase, yBase)
%   out.best       struct with the minimum of Z and where it is
if nargin < 7 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
eo = struct();
for f = {'track', 'V_grid', 'n_loops', 'mesh_m', 'bench', 'V', 'full'}
    if isfield(opts, f{1}), eo.(f{1}) = opts.(f{1}); end
end
xs = xs(:)'; ys = ys(:)';
nx = numel(xs); ny = numel(ys); n = nx * ny;
[IX, IY] = meshgrid(1:nx, 1:ny);
ix = IX(:); iy = IY(:);
prog(0, 'Baseline');
[base, names] = sweepMetric(car, metric, eo);
vals = cell(n, 1);
if getfield_or(opts, 'parallel', false)
    parfor k = 1:n
        c = setNested(setNested(car, pathX, xs(ix(k))), pathY, ys(iy(k)));
        vals{k} = safeMetric(c, metric, eo, names);
    end
else
    for k = 1:n
        c = setNested(setNested(car, pathX, xs(ix(k))), pathY, ys(iy(k)));
        vals{k} = safeMetric(c, metric, eo, names);
        prog(k / n, sprintf('%s = %s, %s = %s', pathX, num2str(xs(ix(k))), pathY, num2str(ys(iy(k)))));
    end
end
nBad = nnz(cellfun(@(v) any(~isfinite(struct2vec(v))), vals));
if nBad > 0, warning('carSweep2D:failed', '%d of %d grid points failed (NaN in the map).', nBad, n); end
Zall = struct();
for m = 1:numel(names)
    Z = nan(ny, nx);
    for k = 1:n
        v = vals{k};
        if isstruct(v), v = v.(names{m}); end
        Z(iy(k), ix(k)) = v;
    end
    Zall.(names{m}) = Z;
end
out = struct('pathX', pathX, 'pathY', pathY, 'xs', xs, 'ys', ys, 'metric', metric, 'names', {names}, ...
    'xBase', getNested(car, pathX), 'yBase', getNested(car, pathY), 'base', base, 'Zall', Zall);
out.Z = Zall.(names{1});
[zmin, kmin] = min(out.Z(:)); [r, c] = ind2sub(size(out.Z), kmin);
out.best = struct('value', zmin, 'x', xs(c), 'y', ys(r), 'gain', baseScalar(base, names{1}) - zmin);   % gain > 0: the best cell beats the current car
prog(1, 'Done');
end

function b = baseScalar(base, name)
if isstruct(base), b = base.(name); else, b = base; end
end

function v = safeMetric(c, metric, eo, names)
% a failing pipeline point becomes NaN instead of aborting the whole map
try
    v = sweepMetric(c, metric, eo);
catch ME
    warning('carSweep2D:point', '%s', ME.message);
    if numel(names) == 1 && strcmp(names{1}, 'value'), v = NaN;
    else, v = struct(); for m = 1:numel(names), v.(names{m}) = NaN; end
    end
end
end

function x = struct2vec(v)
if isstruct(v), x = cellfun(@(f) v.(f), fieldnames(v)); else, x = v; end
end
