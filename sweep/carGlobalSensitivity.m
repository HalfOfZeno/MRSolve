function out = carGlobalSensitivity(car, vars, metric, opts)
%CARGLOBALSENSITIVITY Global (all-parameters-at-once) sensitivity of a
% metric to a set of car parameters, from a Latin-hypercube sample of the
% parameter box: standardized regression coefficients (SRC, signed, the
% linear share of each parameter), partial rank correlation (PRCC, robust
% to nonlinearity) and, with opts.method = 'sobol', Saltelli first-order
% and total-effect Sobol indices (interactions included). OFAT
% (carSensitivity) tells you the slope at the current car; this tells you
% which parameters matter across the whole design box and whether they
% interact.
%
%   out = carGlobalSensitivity(car, vars, 'Autocross')
%   out = carGlobalSensitivity(car, vars, metric, opts)
%     vars   : cellstr / string array of registry paths (bounds from
%              carRegistry / hardpointRegistry, or +-10 % when unknown), or
%              a struct array with .path, .label, .lo, .hi
%     metric : as sweepMetric.m
%     opts   : .N samples (default 8 x number of parameters, min 32),
%              .method 'lhs' (default) | 'sobol' (Saltelli: N*(k+2) runs),
%              .seed (default 1), .parallel (parfor), .progress(frac, msg),
%              .track, .V_grid, .n_loops, .mesh_m, .bench, .V, .full
%   out.vars (paths, labels, bounds), out.X (N x k samples), out.Y (N x 1 or
%   N x nMetrics), out.names (metric fields), and per metric:
%   out.src (k x 1 standardized regression coefficients), out.prcc,
%   out.R2 (linear model fit; low R2 = nonlinear / interacting),
%   out.S1 / out.ST (Sobol, when method = 'sobol'),
%   out.ranking (table sorted by |SRC| or ST)
if nargin < 4 || isempty(opts), opts = struct(); end
prog = getfield_or(opts, 'progress', @(f, m) []);
vars = resolveVars(car, vars);
k = numel(vars);
N = getfield_or(opts, 'N', max(32, 8 * k));
method = lower(getfield_or(opts, 'method', 'lhs'));
rng(getfield_or(opts, 'seed', 1));
lo = [vars.lo]; hi = [vars.hi];
eo = struct();
for f = {'track', 'V_grid', 'n_loops', 'mesh_m', 'bench', 'V', 'full'}
    if isfield(opts, f{1}), eo.(f{1}) = opts.(f{1}); end
end
% ---- sample ----
switch method
    case 'lhs'
        U = lhsUnit(N, k);
        X = lo + U .* (hi - lo);
    case 'sobol'
        A = lhsUnit(N, k); B = lhsUnit(N, k);
        U = [A; B];
        for j = 1:k
            ABj = A; ABj(:, j) = B(:, j);
            U = [U; ABj]; %#ok<AGROW>
        end
        X = lo + U .* (hi - lo);
    otherwise
        error('carGlobalSensitivity:method', 'method must be ''lhs'' or ''sobol''.');
end
n = size(X, 1);
% ---- evaluate ----
prog(0, sprintf('%d runs', n));
[base, names] = sweepMetric(car, metric, eo);
nm = numel(names);
Y = nan(n, nm);
paths = {vars.path};
if getfield_or(opts, 'parallel', false)
    parfor i = 1:n
        Y(i, :) = evalRow(car, paths, X(i, :), metric, eo, names);
    end
else
    for i = 1:n
        Y(i, :) = evalRow(car, paths, X(i, :), metric, eo, names);
        prog(i / n, sprintf('run %d / %d', i, n));
    end
end
nBad = nnz(any(~isfinite(Y), 2));
if nBad > 0, warning('carGlobalSensitivity:failed', '%d of %d runs failed (dropped from the statistics).', nBad, n); end
out = struct('vars', vars, 'X', X, 'Y', Y, 'names', {names}, 'metric', metric, 'method', method, 'N', N, 'base', base, 'nFailed', nBad);
% ---- statistics per metric ----
for m = 1:nm
    y = Y(:, m);
    ok = isfinite(y);
    Xs = X(ok, :); ys = y(ok);
    % standardized regression coefficients
    Xz = (Xs - mean(Xs)) ./ max(std(Xs), eps);
    yz = (ys - mean(ys)) / max(std(ys), eps);
    b = [ones(size(yz)) Xz] \ yz;
    src = b(2:end);
    yhat = [ones(size(yz)) Xz] * b;
    R2 = 1 - sum((yz - yhat).^2) / max(sum(yz.^2), eps);
    % partial rank correlation
    prcc = zeros(k, 1);
    Rx = rankCols(Xs); Ry = rankCols(ys);
    for j = 1:k
        others = [ones(size(Ry)) Rx(:, [1:j-1, j+1:k])];
        rx = Rx(:, j) - others * (others \ Rx(:, j));
        ry = Ry - others * (others \ Ry);
        cc = corrcoef(rx, ry); prcc(j) = cc(1, 2);
    end
    S = struct('src', src, 'prcc', prcc, 'R2', R2);
    if strcmp(method, 'sobol')
        yA = y(1:N); yB = y(N+1:2*N);
        S1 = zeros(k, 1); ST = zeros(k, 1);
        varY = var([yA; yB], 'omitnan');
        for j = 1:k
            yAB = y(2*N + (j-1)*N + (1:N));
            S1(j) = mean(yB .* (yAB - yA), 'omitnan') / varY;              % Saltelli 2010 (Jansen)
            ST(j) = 0.5 * mean((yA - yAB).^2, 'omitnan') / varY;
        end
        S.S1 = S1; S.ST = ST;
        [~, order] = sort(ST, 'descend');
        S.ranking = table(string({vars(order).label})', string(paths(order))', src(order), prcc(order), S1(order), ST(order), ...
            'VariableNames', {'parameter', 'path', 'SRC', 'PRCC', 'S1', 'ST'});
    else
        [~, order] = sort(abs(src), 'descend');
        S.ranking = table(string({vars(order).label})', string(paths(order))', src(order), prcc(order), ...
            'VariableNames', {'parameter', 'path', 'SRC', 'PRCC'});
    end
    if nm == 1
        fn = fieldnames(S); for q = 1:numel(fn), out.(fn{q}) = S.(fn{q}); end
    else
        out.per.(names{m}) = S;
        if m == 1, fn = fieldnames(S); for q = 1:numel(fn), out.(fn{q}) = S.(fn{q}); end, end
    end
end
prog(1, 'Done');
end

function y = evalRow(car, paths, x, metric, eo, names)
c = car;
for j = 1:numel(paths), c = setNested(c, paths{j}, x(j)); end
try
    v = sweepMetric(c, metric, eo);
catch ME
    warning('carGlobalSensitivity:point', '%s', ME.message);
    v = NaN;
end
y = nan(1, numel(names));
if isstruct(v)
    for m = 1:numel(names), y(m) = v.(names{m}); end
else
    y(1) = v;
end
end

function R = rankCols(X)
% column-wise ranks (average ranks for ties), no toolbox needed
R = zeros(size(X));
for j = 1:size(X, 2)
    [~, order] = sort(X(:, j)); r = zeros(size(order)); r(order) = 1:numel(order);
    [u, ~, g] = unique(X(:, j));
    if numel(u) < numel(g), r = accumarray(g, r, [], @mean); r = r(g); end
    R(:, j) = r;
end
end

function U = lhsUnit(N, k)
% Latin hypercube in [0, 1]^k (no toolbox needed)
U = zeros(N, k);
for j = 1:k
    U(:, j) = (randperm(N)' - rand(N, 1)) / N;
end
end

function vars = resolveVars(car, vars)
if isstruct(vars), return, end
paths = string(vars);
R = [carRegistry(); hardpointRegistry(car)];
vars = struct('path', {}, 'label', {}, 'lo', {}, 'hi', {});
for i = 1:numel(paths)
    j = find(R.path == paths(i), 1);
    x0 = getNested(car, char(paths(i)));
    if isempty(j)
        lab = paths(i); lo = x0 * 0.9; hi = x0 * 1.1; if x0 == 0, lo = -0.05; hi = 0.05; end
        if lo > hi, [lo, hi] = deal(hi, lo); end
    else
        lab = R.label(j); lo = R.lo(j); hi = R.hi(j);
    end
    vars(end+1) = struct('path', char(paths(i)), 'label', char(lab), 'lo', lo, 'hi', hi); %#ok<AGROW>
end
end
