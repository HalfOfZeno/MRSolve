function H = vizFrameSkus(ax, R)
%VIZFRAMESKUS The tube order of the frame: total cut length per tube SKU as bars, each annotated with the 6 m stock
% lengths to buy and the number of members cut from it, the baseline order as ghost bars when given, and the total
% frame tube mass against the baseline in the title (MR004 dashboards, 4 Nov 2026).
%
%   H = vizFrameSkus(ax, R)
%   ax          axes ([] = a new figure)
%   R.skus      table: sku (string: tube catalogue names - "1.000x0.049" = OD x wall in inches, "25x1.5" metric mm),
%               od_mm, wall_mm, count, totalLength_m
%   R.baseline  (optional) the same struct shape for the reference frame (e.g. the pre-optimisation frame). When it
%               carries .members (sku, od_mm, wall_mm, length_mm, removed, role) the ghost order is rebuilt from them:
%               the engine tie (role 'engine', modelled as a 60 x 6 tube) is left out and every section is named like
%               the design SKU of the same OD / wall (optimizeFrameMembers names its baseline sections '%gx%g' in mm,
%               which never matched the design's catalogue names)
%   R.mass_kg   (optional) frame tube mass; else the sum of R.members.mass_kg over the members not removed; else
%               computed from the SKU table (steel, 7850 kg/m^3 - frameTorsionFE's rho). Same order for R.baseline.
%   H.ax, H.bar, H.ghost, H.labels, H.stock (stock lengths per SKU, bar order), H.sku (bar order), H.mass_kg,
%   H.baseMass_kg, H.note
%
% Stock: ceil(1.10 x total length / 6 m) per SKU - 6 m is the usual 4130 / E355 tube stock length and the 10 % is
% the cut / cope / scrap allowance (no nesting: a tube is never welded from two offcuts).
%
% Teaching note: every SKU adds a stock length's worth of scrap, a separate order line and a separate mitre /
% notch setup, so an optimiser that saves 50 g by inventing a fourth tube size can cost more than it saves.
% Merging a short SKU into its larger neighbour costs a few hundred grams and often removes a whole 6 m length.
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
H = struct('ax', ax, 'bar', [], 'ghost', [], 'labels', gobjects(0), 'stock', [], 'sku', strings(0, 1), 'mass_kg', NaN, 'baseMass_kg', NaN, 'note', '');
K = skuTable(R);
if isempty(K)
    H.note = 'no tube SKUs (R.skus)'; noData(ax, H.note, c); return
end
hasBase = nargin >= 2 && isstruct(R) && isfield(R, 'baseline') && ~isempty(R.baseline);
B = []; if hasBase, B = baselineTable(R.baseline, K); end
% bar order: every SKU of the design and the baseline, by OD then wall
allSku = unique([K.sku; strings(0, 1); skuOrEmpty(B)], 'stable');
ow = nan(numel(allSku), 2);
for k = 1:numel(allSku)
    j = find(K.sku == allSku(k), 1);
    if ~isempty(j), ow(k, :) = [K.od_mm(j), K.wall_mm(j)];
    elseif ~isempty(B), j = find(B.sku == allSku(k), 1); ow(k, :) = [B.od_mm(j), B.wall_mm(j)]; end
end
[~, o] = sortrows(ow, [1 2]); allSku = allSku(o); nS = numel(allSku);
lenOf = @(T) arrayfun(@(s) sum(T.totalLength_m(T.sku == s)), allSku);
cntOf = @(T) arrayfun(@(s) sum(T.count(T.sku == s)), allSku);
Lm = lenOf(K); N = cntOf(K);
stock = ceil(1.10 * Lm / 6 - 1e-9);
X = categorical(cellstr(allSku), cellstr(allSku));
if ~isempty(B)
    Lb = lenOf(B);
    H.ghost = bar(ax, X, Lb, 0.7, 'FaceColor', c.neutral, 'FaceAlpha', 0.18, 'EdgeColor', c.neutral, 'LineStyle', '--', 'DisplayName', 'baseline');
end
H.bar = bar(ax, X, Lm, 0.45, 'FaceColor', c.accent, 'EdgeColor', 'none', 'DisplayName', 'this frame');
top = max([Lm(:); 0]); if ~isempty(B), top = max([top; Lb(:)]); end
for k = 1:nS
    if Lm(k) <= 0, continue, end
    H.labels(end + 1) = text(ax, k, Lm(k), sprintf('%d x 6 m\n%d tubes, %.1f m', stock(k), N(k), Lm(k)), ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8);
end
% 6 m stock steps as faint references
for s = 6:6:max(6, 6 * ceil(1.10 * top / 6)), yline(ax, s / 1.10, ':', 'Color', c.neutral, 'HandleVisibility', 'off'); end
ylim(ax, [0, max(1, 1.3 * top)]);
ylabel(ax, 'total cut length [m]'); xlabel(ax, 'tube SKU (OD x wall: x.xxx = inches, else mm)');
set(ax, 'TickLabelInterpreter', 'none');
% mass
H.mass_kg = frameMass(R, K); if ~isempty(B), H.baseMass_kg = frameMass(R.baseline, B); end
ttl = sprintf('Tube order: %d SKUs, %.1f m, %d x 6 m stock lengths', nnz(Lm > 0), sum(Lm), sum(stock));
if isfinite(H.mass_kg), ttl = sprintf('%s; frame tubes %.2f kg', ttl, H.mass_kg); end
if isfinite(H.mass_kg) && isfinite(H.baseMass_kg)
    d = H.mass_kg - H.baseMass_kg;
    ttl = sprintf('%s vs baseline %.2f kg (%+.2f kg, %+.1f %%)', ttl, H.baseMass_kg, d, 100 * d / H.baseMass_kg);
end
title(ax, ttl, 'FontWeight', 'normal', 'Interpreter', 'none');
subtitle(ax, 'stock = ceil(1.10 L / 6 m) per SKU (10 % cut / scrap); dotted lines: where the next 6 m length starts', 'FontSize', 8, 'Color', c.neutral);
legend(ax, 'Location', 'northeast');
H.stock = stock; H.sku = allSku;
end

function K = skuTable(R)
% the SKU table of R (or []), with sku as string and the numeric columns present
K = [];
if ~isstruct(R) || ~isfield(R, 'skus') || ~istable(R.skus) || height(R.skus) == 0, return, end
K = R.skus; v = K.Properties.VariableNames;
if ~ismember('totalLength_m', v), K = []; return, end
if ~ismember('sku', v)
    if all(ismember({'od_mm', 'wall_mm'}, v)), K.sku = compose("%.3fx%.3f", K.od_mm / 25.4, K.wall_mm / 25.4); else, K = []; return, end
end
K.sku = string(K.sku);
if ~ismember('od_mm', v), K.od_mm = nan(height(K), 1); end
if ~ismember('wall_mm', v), K.wall_mm = nan(height(K), 1); end
if ~ismember('count', v), K.count = nan(height(K), 1); end
end

function B = baselineTable(Rb, K)
% the reference frame's order from its member table when it has one: the engine tie left out, every section named like
% the design SKU K of the same OD / wall (within 0.05 mm), else in the inch convention; skuTable(Rb) otherwise
B = [];
need = {'od_mm', 'wall_mm', 'length_mm'};
if ~(isstruct(Rb) && isfield(Rb, 'members') && istable(Rb.members) && all(ismember(need, Rb.members.Properties.VariableNames)))
    B = skuTable(Rb); return
end
M = Rb.members; v = M.Properties.VariableNames;
keep = isfinite(M.od_mm) & isfinite(M.wall_mm) & M.od_mm > 0;
if ismember('removed', v), keep = keep & ~logical(M.removed); end
if ismember('role', v), keep = keep & ~strcmp(cellstr(M.role), 'engine'); end
if ismember('sku', v), keep = keep & ~ismember(string(M.sku), ["engine", "removed"]); end
M = M(keep, :); if isempty(M), return, end
[u, ~, iu] = unique(round([M.od_mm, M.wall_mm], 4), 'rows');
nm = strings(size(u, 1), 1);
for k = 1:size(u, 1)
    j = find(abs(K.od_mm - u(k, 1)) < 0.05 & abs(K.wall_mm - u(k, 2)) < 0.05, 1);
    if ~isempty(j), nm(k) = K.sku(j); else, nm(k) = compose("%.3fx%.3f", u(k, 1) / 25.4, u(k, 2) / 25.4); end
end
B = table(nm, u(:, 1), u(:, 2), accumarray(iu, 1), accumarray(iu, M.length_mm) / 1000, ...
    'VariableNames', {'sku', 'od_mm', 'wall_mm', 'count', 'totalLength_m'});
end

function s = skuOrEmpty(B)
if isempty(B), s = strings(0, 1); else, s = B.sku; end
end

function m = frameMass(R, K)
% R.mass_kg, else the members not removed, else steel tube mass from the SKU table
m = NaN;
if isfield(R, 'mass_kg') && isscalar(R.mass_kg) && isfinite(R.mass_kg), m = R.mass_kg; return, end
if isfield(R, 'members') && istable(R.members) && ismember('mass_kg', R.members.Properties.VariableNames)
    keep = true(height(R.members), 1);
    if ismember('removed', R.members.Properties.VariableNames), keep = ~logical(R.members.removed); end
    m = sum(R.members.mass_kg(keep), 'omitnan'); return
end
if all(isfinite(K.od_mm)) && all(isfinite(K.wall_mm))
    A = pi / 4 * (K.od_mm.^2 - (K.od_mm - 2 * K.wall_mm).^2);                 % mm^2
    m = sum(7.85e-6 * A .* K.totalLength_m * 1000);                           % kg
end
end

function noData(ax, msg, c)
text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral, 'Interpreter', 'none');
set(ax, 'XTick', [], 'YTick', []);
end
