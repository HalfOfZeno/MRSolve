function H = vizFrameMembers(ax, R, mode)
%VIZFRAMEMEMBERS 3-D view of the tube-frame members coloured by tube SKU, FSAE rule class, governing utilisation or
% torsional strain-energy share (MR004 dashboards, 4 Nov 2026). Line width scales with the tube OD; members the
% optimiser removed are drawn thin, dashed and grey.
%
%   H = vizFrameMembers(ax, R)            mode 'sku'
%   H = vizFrameMembers(ax, R, mode)      mode 'sku' | 'ruleClass' | 'stress' | 'fatigue' | 'energy'
%   ax         axes ([] = a new figure)
%   R.X        N x 3 node coordinates [mm], car frame (X rearward, Y left, Z up)
%   R.E        M x 2 node indices, one row per member
%   R.members  table, one row per member (opt/optimizeFrameMembers contract): member, ruleClass ('A' | 'B' | 'C' |
%              'D' | 'NS'), od_mm, wall_mm, sku ("1.000x0.049", inches), length_mm, mass_kg, stressRatio,
%              bucklingRatio, energyShare, removed (logical). Row k belongs to R.E(k, :); when R.lab (M x 1 member
%              labels, frameTorsionFE naming) is given the rows are matched by R.members.member instead.
%              Missing columns degrade: no od_mm -> one line width; no column for the mode -> grey with a note.
%   H.ax, H.lines (one patch per line width / style), H.group (M x 1: the H.lines entry drawing member e),
%   H.color (M x 3 drawn colour), H.width (M x 1 drawn line width), H.removed (M x 1), H.legend | H.colorbar,
%   R.elementRatios (optional, 'fatigue' mode) table static, buckling, fatigue, staticCase on the optimiser's FULL beam
%              model (R.FM.E); R.keepElements maps the rows of R.E into it (optimizeFrameMembers contract, 4 Nov 2026)
%   H.mode, H.value (M x 1 colour value of 'stress' / 'fatigue' / 'energy', NaN otherwise), H.note
%
% 'stress' colours the GOVERNING utilisation max(stressRatio, bucklingRatio) per member - stressRatio already holds
% the lap-spectrum fatigue ratio where fatigue governs (governingCase 'Fatigue (lap spectrum)') (> 1 fails: red ring
% at mid-span); 'fatigue' colours each ELEMENT's Miner fatigue utilisation (R.elementRatios.fatigue: welded-joint
% detail category on the lap spectrum, > 1 fails); 'energy' colours the share of the torsional strain energy
% (structure/frameTorsionFE.m, T.sens) in %.
%
% Teaching note: read 'energy' and 'stress' together. A tube that carries a large share of the torsional strain
% energy is where the stiffness comes from - upsizing it buys K; a tube with a low energy share AND a low
% utilisation is parasitic mass, a candidate to downsize or delete unless its rule class ('ruleClass': F.3.2 Size
% A / B / C) fixes the minimum tube. Stiffness per kg is won by triangulating the bays that carry the shear, not by
% thick walls everywhere (see the teaching note of structure/frameTorsionFE.m).
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
if nargin < 3 || isempty(mode), mode = 'sku'; end
mode = char(mode);
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
H = struct('ax', ax, 'lines', gobjects(0, 1), 'group', [], 'color', [], 'width', [], 'removed', [], 'legend', [], 'colorbar', [], ...
    'mode', mode, 'value', [], 'note', '');
if nargin < 2 || ~isstruct(R) || ~isfield(R, 'X') || ~isfield(R, 'E') || isempty(R.X) || isempty(R.E)
    H.note = 'no frame (R.X / R.E)'; noData(ax, H.note, c); return
end
X = R.X; E = R.E; nE = size(E, 1);
% ---- align the member table with R.E ------------------------------------------------------------------------------
Mt = []; idx = nan(nE, 1); notes = {};
if isfield(R, 'members') && istable(R.members) && height(R.members) > 0
    Mt = R.members;
    if isfield(R, 'lab') && numel(R.lab) == nE && ismember('member', Mt.Properties.VariableNames)
        [tf, loc] = ismember(string(R.lab(:)), string(Mt.member)); idx(tf) = loc(tf);
        if any(~tf), notes{end + 1} = sprintf('%d members not in the table', nnz(~tf)); end
    elseif height(Mt) == nE
        idx = (1:nE)';
    else
        notes{end + 1} = sprintf('member table has %d rows for %d members: ignored', height(Mt), nE); Mt = [];
    end
else
    notes{end + 1} = 'no member table: geometry only';
end
od = col(Mt, idx, 'od_mm', NaN); wall = col(Mt, idx, 'wall_mm', NaN);
isRem = col(Mt, idx, 'removed', false);
mass = col(Mt, idx, 'mass_kg', NaN); len = col(Mt, idx, 'length_mm', NaN);
Lgeo = vecnorm(X(E(:, 2), :) - X(E(:, 1), :), 2, 2); len(isnan(len)) = Lgeo(isnan(len));
% ---- line width ~ OD ------------------------------------------------------------------------------------------
lw = 2.2 * ones(nE, 1);
if any(isfinite(od))
    o = od; o(~isfinite(o)) = median(od, 'omitnan'); lo = min(o); hi = max(o);
    if hi - lo > 0.5, lw = 1.2 + 3.3 * (o - lo) / (hi - lo); else, lw = 2.2 * o / max(o); end
end
% ---- colour per member ----------------------------------------------------------------------------------------
val = nan(nE, 1); cats = strings(nE, 1); cmap = []; clim_ = []; cbLabel = '';
switch lower(mode)
    case 'sku'
        cats = col(Mt, idx, 'sku', "");
        noSku = cats == "" & isfinite(od) & isfinite(wall);
        cats(noSku) = compose("%.3fx%.3f", od(noSku) / 25.4, wall(noSku) / 25.4);
        modeLabel = 'tube SKU (OD x wall, in)';
    case 'ruleclass'
        cats = col(Mt, idx, 'ruleClass', ""); modeLabel = 'FSAE rule class (F.3.2)';
    case 'stress'
        s = col(Mt, idx, 'stressRatio', NaN); b = col(Mt, idx, 'bucklingRatio', NaN);
        val = max(s, b);                                                   % NaN-omitting: either ratio alone counts
        cmap = ramp([c.ok; c.series(5, :); c.warn]); clim_ = [0, max(1.2, ceil(10 * max(val(~isRem), [], 'omitnan')) / 10)];
        cbLabel = 'governing utilisation max(static / fatigue, column) [-]'; modeLabel = 'utilisation';
    case 'fatigue'
        val = elementCol(R, 'fatigue', nE);
        cmap = ramp([c.ok; c.series(5, :); c.warn]); clim_ = [0, max(1.2, ceil(10 * max(val(~isRem), [], 'omitnan')) / 10)];
        cbLabel = 'fatigue utilisation (lap spectrum, Miner) [-]'; modeLabel = 'fatigue utilisation';
    case 'energy'
        val = 100 * col(Mt, idx, 'energyShare', NaN);
        cmap = ramp([c.neutral; c.front; c.rear]); clim_ = [0, max(1e-3, max(val, [], 'omitnan'))];
        cbLabel = 'share of the torsional strain energy [%]'; modeLabel = 'strain-energy share';
    otherwise
        notes{end + 1} = sprintf('unknown mode ''%s'': geometry only', mode); modeLabel = 'geometry';
end
if any(strcmpi(mode, {'stress', 'fatigue', 'energy'})) && all(isnan(val(~isRem)))
    notes{end + 1} = sprintf('no %s data', modeLabel); cmap = [];
end
cl = repmat(c.neutral, nE, 1); legendCats = strings(0, 1); legendCol = zeros(0, 3);
if any(strcmpi(mode, {'sku', 'ruleclass'}))
    have = cats ~= "";
    if ~any(have(~isRem)), notes{end + 1} = sprintf('no %s data', modeLabel);
    else
        u = unique(cats(have));
        if strcmpi(mode, 'ruleclass')
            order = ["A" "B" "C" "D" "NS"]; [~, r] = ismember(u, order); r(r == 0) = numel(order) + (1:nnz(r == 0)); [~, o] = sort(r); u = u(o);
        else
            ow = nan(numel(u), 2); for k = 1:numel(u), j = find(cats == u(k), 1); ow(k, :) = [od(j), wall(j)]; end
            [~, o] = sortrows(ow, [1 2]); u = u(o);
        end
        for k = 1:numel(u)
            ck = c.series(mod(k - 1, size(c.series, 1)) + 1, :) * (1 - 0.35 * floor((k - 1) / size(c.series, 1)));
            cl(cats == u(k), :) = repmat(ck, nnz(cats == u(k)), 1); legendCats(end + 1) = u(k); legendCol(end + 1, :) = ck; %#ok<AGROW>
        end
    end
elseif ~isempty(cmap)
    t = (val - clim_(1)) / diff(clim_); t = min(max(t, 0), 1);
    ok = isfinite(t); cl(ok, :) = cmap(1 + round(t(ok) * (size(cmap, 1) - 1)), :);
end
% ---- draw ------------------------------------------------------------------------------------------------------
% one patch per line width (members as 2-vertex faces, per-member truecolour): a handful of graphics objects instead
% of one per tube keeps the app responsive; H.group(e) is the H.lines entry that draws member e
lw = round(20 * lw) / 20; lw(isRem) = 0.6; cl(isRem, :) = repmat(c.neutral, nnz(isRem), 1);
key = lw + 100 * isRem; [uk, ~, H.group] = unique(key);
H.lines = gobjects(numel(uk), 1);
for g = 1:numel(uk)
    m = find(H.group == g); nm = numel(m);
    V = zeros(2 * nm, 3); V(1:2:end, :) = X(E(m, 1), :); V(2:2:end, :) = X(E(m, 2), :);
    C = zeros(2 * nm, 3); C(1:2:end, :) = cl(m, :); C(2:2:end, :) = cl(m, :);
    if uk(g) >= 100, ls = '--'; else, ls = '-'; end
    H.lines(g) = patch(ax, 'Vertices', V, 'Faces', reshape(1:2 * nm, 2, []).', 'FaceVertexCData', C, 'FaceColor', 'none', ...
        'EdgeColor', 'flat', 'LineWidth', lw(m(1)), 'LineStyle', ls, 'HandleVisibility', 'off');
end
plot3(ax, X(:, 1), X(:, 2), X(:, 3), '.', 'Color', c.neutral, 'MarkerSize', 6, 'HandleVisibility', 'off');
H.value = val; H.color = cl; H.width = lw; H.removed = isRem;
isUtil = any(strcmpi(mode, {'stress', 'fatigue'}));
if isUtil && ~isempty(cmap)
    bad = find(val > 1 & ~isRem);
    if ~isempty(bad)
        mid = (X(E(bad, 1), :) + X(E(bad, 2), :)) / 2;
        plot3(ax, mid(:, 1), mid(:, 2), mid(:, 3), 'o', 'Color', c.warn, 'MarkerSize', 10, 'LineWidth', 1.8, 'DisplayName', sprintf('%s > 1 (%d)', modeLabel, numel(bad)));
    end
end
for k = 1:numel(legendCats)
    plot3(ax, NaN, NaN, NaN, '-', 'Color', legendCol(k, :), 'LineWidth', 3, 'DisplayName', sprintf('%s (%d)', legendCats(k), nnz(cats == legendCats(k) & ~isRem)));
end
if any(isRem), plot3(ax, NaN, NaN, NaN, '--', 'Color', c.neutral, 'LineWidth', 0.8, 'DisplayName', sprintf('removed (%d)', nnz(isRem))); end
if ~isempty(cmap) && any(strcmpi(mode, {'stress', 'fatigue', 'energy'}))
    colormap(ax, cmap); clim(ax, clim_); H.colorbar = colorbar(ax); H.colorbar.Label.String = cbLabel;
end
if ~isempty(legendCats) || any(isRem) || (isUtil && any(val > 1 & ~isRem))
    H.legend = legend(ax, 'Location', 'northeastoutside', 'Interpreter', 'none');
end
axis(ax, 'equal', 'tight'); view(ax, 3);
lims = [xlim(ax); ylim(ax); zlim(ax)]; d = 0.06 * max(diff(lims, 1, 2));          % a little room around the frame
xlim(ax, lims(1, :) + [-d d]); ylim(ax, lims(2, :) + [-d d]); zlim(ax, lims(3, :) + [-d d]);
xlabel(ax, 'X [mm] rearward'); ylabel(ax, 'Y [mm] left'); zlabel(ax, 'Z [mm] up');
% ---- title ---------------------------------------------------------------------------------------------------
keep = ~isRem; tmass = sum(mass(keep), 'omitnan');
ttl = sprintf('Frame members by %s: %d tubes', modeLabel, nnz(keep));
if any(isRem), ttl = sprintf('%s (%d removed)', ttl, nnz(isRem)); end
ttl = sprintf('%s, %.1f m', ttl, sum(len(keep)) / 1000);
if any(isfinite(mass(keep))), ttl = sprintf('%s, %.2f kg', ttl, tmass); end
if isUtil && any(isfinite(val(keep))), ttl = sprintf('%s, max %.2f', ttl, max(val(keep))); end
title(ax, ttl, 'FontWeight', 'normal', 'Interpreter', 'none');
sub = 'line width ~ tube OD';
if ~isempty(notes), sub = [sub '   (' strjoin(notes, '; ') ')']; end
subtitle(ax, sub, 'FontSize', 8, 'Color', c.neutral, 'Interpreter', 'none');
H.note = strjoin(notes, '; ');
end

function v = col(T, idx, name, dflt)
% column NAME of the member table T aligned with the members (idx: table row per member, NaN = absent)
n = numel(idx); ok = ~isnan(idx);
textual = ischar(dflt) || isstring(dflt);
if textual, v = repmat(string(dflt), n, 1); else, v = repmat(dflt, n, 1); end
if isempty(T) || ~ismember(name, T.Properties.VariableNames), return, end
src = T.(name);
if textual, src = string(src); src(ismissing(src)) = string(dflt); v(ok) = src(idx(ok));
elseif islogical(dflt), x = double(src(idx(ok))); x(isnan(x)) = 0; v(ok) = x ~= 0;
elseif iscell(src) || isstring(src), v(ok) = str2double(string(src(idx(ok))));
else, v(ok) = double(src(idx(ok)));
end
end

function v = elementCol(R, name, nE)
% column NAME of R.elementRatios for the drawn elements R.E (nE): the table is on the optimiser's full beam model, so
% its rows are picked by R.keepElements; a table with exactly nE rows is taken as aligned; NaN otherwise
v = nan(nE, 1);
if ~isstruct(R) || ~isfield(R, 'elementRatios') || ~istable(R.elementRatios) || ~ismember(name, R.elementRatios.Properties.VariableNames), return, end
x = double(R.elementRatios.(name)(:));
if isfield(R, 'keepElements') && numel(R.keepElements) == nE && all(R.keepElements(:) >= 1 & R.keepElements(:) <= numel(x))
    v = x(R.keepElements(:));
elseif numel(x) == nE
    v = x;
end
end

function m = ramp(C)
% 64-level colour map through the rows of C
m = interp1(linspace(0, 1, size(C, 1)), C, linspace(0, 1, 64));
end

function noData(ax, msg, c)
text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral, 'Interpreter', 'none');
set(ax, 'XTick', [], 'YTick', []);
end
