function H = vizStages(parent, ranked, opts)
%VIZSTAGES Stage-by-stage convergence of the ranked (lexicographic)
% optimizer: one tile per target, the metric's value after every stage
% (its own stage marked), the target as a band / line / floor, and the
% tolerance it was held within once set - so a design review can see which
% target cost which later one some of its margin. The last tile is the
% final error of every stage in units of its tolerance (<= 1 = met).
%
%   H = vizStages(parent, result.ranked)   result from optimizeCorner(...,
%                                           'method', 'ranked') or
%                                           optimizeCornerRanked
%   H = vizStages(parent, ranked, opts)    opts.title
%   parent: figure / uipanel / tiledlayout; H.tl, H.ax
if nargin < 3 || isempty(opts), opts = struct(); end
c = vizColors();
stages = [reshape(ranked.cornerStages, 1, []), reshape(ranked.actuationStages, 1, [])];
hist = ranked.history;
nS = numel(stages); nH = numel(hist);
ns = nS + 1;
nc = min(4, ns); nr = ceil(ns / nc);
if isa(parent, 'matlab.graphics.layout.TiledChartLayout'), tl = parent; tl.GridSize = [nr nc];
else, tl = tiledlayout(parent, nr, nc, 'TileSpacing', 'compact', 'Padding', 'compact'); end
H = struct('tl', tl, 'ax', gobjects(1, ns));
units = struct('rollCamber', '-', 'rcHeight', 'mm', 'bumpSteer', 'deg rms', 'rcMigration', 'mm rms', 'anti', '%', 'kpi', 'deg', ...
    'scrub', 'mm', 'caster', 'deg', 'trail', 'mm', 'ackermann', '%', 'motionRatio', '-', 'progression', '-');
for k = 1:nS
    ax = nexttile(tl, k); H.ax(k) = ax; hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
    st = stages(k);
    v = nan(1, nH);
    for j = 1:nH, if isfield(hist(j).metrics, st.metric), v(j) = hist(j).metrics.(st.metric); end, end
    x = 1:nH;
    switch st.type
        case 'band', vizBand(ax, st.target, 'y');
        case 'value', yline(ax, st.target, '-', 'Color', c.ok, 'LineWidth', 1.2, 'HandleVisibility', 'off');
        case 'floor', yline(ax, st.target, '-', 'Color', c.ok, 'LineWidth', 1.2, 'HandleVisibility', 'off'); yregion(ax, st.target, st.target + 1e9, 'FaceColor', c.ok, 'FaceAlpha', 0.04, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
    % the tolerance window held from this stage on (achieved error + tol)
    if k <= nH && isfinite(v(k))
        held = heldWindow(st, v(k));
        patch(ax, [k nH + 0.5 nH + 0.5 k], [held(1) held(1) held(2) held(2)], c.accent, 'FaceAlpha', 0.10, 'EdgeColor', c.accent, 'LineStyle', ':', 'HandleVisibility', 'off');
    end
    plot(ax, x, v, '-o', 'Color', c.front, 'LineWidth', 1.6, 'MarkerFaceColor', c.front, 'MarkerSize', 4, 'HandleVisibility', 'off');
    if k <= nH, plot(ax, k, v(k), 'o', 'MarkerSize', 10, 'Color', c.warn, 'LineWidth', 1.5, 'HandleVisibility', 'off'); end
    xlim(ax, [0.5, nH + 0.5]); set(ax, 'XTick', x);
    title(ax, sprintf('%d. %s', k, st.metric), 'FontWeight', 'normal');
    subtitle(ax, sprintf('%s   final %.4g   error %.3g (tol %g)', describe(st), stages(k).value, stages(k).error, st.tol), 'FontSize', 8);
    ylabel(ax, getfield_or(units, st.metric, ''));
    if k > ns - nc, xlabel(ax, 'after stage'); end
    yl = ylim(ax); if st.type ~= "floor", ylim(ax, yl); else, ylim(ax, [min(yl(1), st.target - 0.05 * (yl(2) - st.target)), yl(2)]); end
end
% summary tile: final error / tolerance per stage
ax = nexttile(tl, ns); H.ax(ns) = ax; hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
e = [stages.error] ./ [stages.tol];
hb = bar(ax, 1:nS, e, 'FaceColor', c.ok, 'EdgeColor', 'none'); %#ok<NASGU>
bad = e > 1;
if any(bad), bar(ax, find(bad), e(bad), 'FaceColor', c.warn, 'EdgeColor', 'none'); end
yline(ax, 1, '--', 'Color', c.neutral, 'Label', 'tolerance');
set(ax, 'XTick', 1:nS, 'XTickLabel', {stages.metric}); xtickangle(ax, 40);
ylabel(ax, 'final error / tolerance'); title(ax, 'All targets at the final design', 'FontWeight', 'normal');
ylim(ax, [0, max(1.2, 1.1 * max(e))]);
ttl = getfield_or(opts, 'title', sprintf('Ranked optimizer: %d stages in order of points at stake', nS));
title(tl, ttl, 'FontWeight', 'normal');
end

function w = heldWindow(st, v)
e = stageError(struct(st.metric, v), st) + st.tol;
switch st.type
    case 'band', w = [st.target(1) - e, st.target(2) + e];
    case 'value', w = st.target + [-e e];
    case 'floor', w = [-1e9, st.target + e];
end
end

function s = describe(st)
switch st.type
    case 'band', s = sprintf('band %g..%g', st.target);
    case 'value', s = sprintf('target %g', st.target);
    case 'floor', s = sprintf('>= %g, lower is better', st.target);
end
end
