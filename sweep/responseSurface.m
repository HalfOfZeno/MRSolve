function RS = responseSurface(fun, lo, hi, opts)
%RESPONSESURFACE Latin Hypercube sampling + quadratic response surface with a
% hold-out check (2 Nov 2026, Gap Analysis item 4).
%
%   RS = responseSurface(fun, lo, hi)      RS = responseSurface(fun, lo, hi, opts)
%   fun      @(x) row vector of nOut responses for one 1 x nVar input row
%   lo, hi   1 x nVar bounds of the sampled box
%   opts.N        fit samples (default 3 x the number of quadratic terms)
%   opts.nHold    hold-out samples, separate LHS (default round(N/4))
%   opts.parallel true: parfor over the samples (default true if a pool exists
%                 or can start)
%   opts.seed     rng seed (default 7)
%   opts.names    variable names for the report
%   RS.predict(X) n x nOut predictions; RS.X/Y (fit), RS.Xh/Yh (hold-out),
%   RS.R2 (fit), RS.R2hold, RS.rmseHold, RS.maxErrHold (per output),
%   RS.beta (terms x nOut), RS.interactions (table of the cross terms,
%   normalised: effect of moving both inputs end to end together beyond the
%   sum of their separate effects)
%
% WHY. A tornado moves one input at a time and cannot see interactions (mass x
% grip, CG height x wheelbase); a quadratic fitted to an LHS covers them with
% ~3 runs per term. LHS splits each input range into N equal slices and puts
% exactly one sample in each - like tasting every course of a menu once
% instead of the same dish N times. The hold-out set tells you whether the
% surface can be trusted inside the box; outside it, it cannot (keep the
% optimizer inside lo..hi).
if nargin < 4 || isempty(opts), opts = struct(); end
nv = numel(lo); nq = 1 + 2 * nv + nv * (nv - 1) / 2;
N = getfield_or(opts, 'N', 3 * nq); nH = getfield_or(opts, 'nHold', round(N / 4));
rng(getfield_or(opts, 'seed', 7));
names = getfield_or(opts, 'names', arrayfun(@(k) sprintf('x%d', k), 1:nv, 'UniformOutput', false));
U = lhsdesign(N, nv, 'criterion', 'maximin', 'iterations', 50);
Uh = lhsdesign(nH, nv, 'criterion', 'maximin', 'iterations', 50);
X = lo + U .* (hi - lo); Xh = lo + Uh .* (hi - lo);
Xall = [X; Xh]; n = size(Xall, 1);
y1 = fun(Xall(1, :)); nOut = numel(y1); Yall = nan(n, nOut); Yall(1, :) = y1;
par = getfield_or(opts, 'parallel', true);
if par
    parfor k = 2:n, Yall(k, :) = fun(Xall(k, :)); end
else
    for k = 2:n, Yall(k, :) = fun(Xall(k, :)); end
end
Y = Yall(1:N, :); Yh = Yall(N+1:end, :);
nrm = @(x) 2 * (x - lo) ./ (hi - lo) - 1;
F = @(x) quadTerms(nrm(x));
ok = all(isfinite(Y), 2);
beta = F(X(ok, :)) \ Y(ok, :);
RS.predict = @(x) F(x) * beta;
RS.beta = beta; RS.lo = lo; RS.hi = hi; RS.names = names;
RS.X = X; RS.Y = Y; RS.Xh = Xh; RS.Yh = Yh;
res = Y(ok, :) - RS.predict(X(ok, :));
RS.R2 = 1 - sum(res.^2) ./ sum((Y(ok, :) - mean(Y(ok, :))).^2);
okh = all(isfinite(Yh), 2); rh = Yh(okh, :) - RS.predict(Xh(okh, :));
RS.R2hold = 1 - sum(rh.^2) ./ sum((Yh(okh, :) - mean(Yh(okh, :))).^2);
RS.rmseHold = sqrt(mean(rh.^2)); RS.maxErrHold = max(abs(rh));
RS.nFailed = nnz(~ok) + nnz(~okh);
% interaction table (cross terms, in the normalised -1..1 units: the term's
% coefficient x 4 is the extra change from moving both inputs end to end)
rows = {}; t = 1 + 2 * nv;
for i = 1:nv
    for j = i+1:nv
        t = t + 1; rows(end+1, :) = [{sprintf('%s x %s', names{i}, names{j})}, num2cell(4 * beta(t, :))]; %#ok<AGROW>
    end
end
RS.interactions = cell2table(rows, 'VariableNames', [{'pair'}, arrayfun(@(k) sprintf('out%d', k), 1:nOut, 'UniformOutput', false)]);
end

function T = quadTerms(Z)
n = size(Z, 1); nv = size(Z, 2);
T = [ones(n, 1), Z, Z.^2];
for i = 1:nv
    for j = i+1:nv, T = [T, Z(:, i) .* Z(:, j)]; end %#ok<AGROW>
end
end
