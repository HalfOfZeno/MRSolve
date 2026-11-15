function h = vizScoreDistribution(ax, V, opts)
%VIZSCOREDISTRIBUTION Score distribution of a Monte Carlo view (viewMonteCarlo) as a histogram with its P10 / P50 /
% P90 and the deterministic score (dashboard M2, 15 Nov 2026).
%
%   h = vizScoreDistribution(ax, V)          V = viewMonteCarlo payload
%   h = vizScoreDistribution(ax, V, opts)    .metric 'capped' (default) | 'uncapped'; .compare (a second view, outline
%                                            histogram); .labelA / .labelB (legend text)
% Reading it: the width between P10 and P90 is what the car's stated uncertainty (CFD factor, driver, tyre ...) is
% worth in points; a capped distribution piles up against the event maxima (A 1.2.8), so its upper tail is short.
% Draws only; no file or solver call.
if nargin < 3, opts = struct(); end
m = getOr(opts, 'metric', 'capped'); B = getOr(opts, 'compare', []);
cla(ax, 'reset'); hold(ax, 'on');
h = struct();
H = V.hist.(m); c = H.edges(1:end - 1) + diff(H.edges) / 2;
h.A = bar(ax, c, H.counts / sum(H.counts), 1, 'FaceColor', [0.20 0.45 0.75], 'EdgeColor', 'none', 'FaceAlpha', 0.75);
hl = h.A; leg = {getOr(opts, 'labelA', 'run A')};
if ~isempty(B)
    HB = B.hist.(m); cB = HB.edges(1:end - 1) + diff(HB.edges) / 2;
    h.B = stairs(ax, [HB.edges(1), cB + diff(HB.edges) / 2], [0, HB.counts / sum(HB.counts)], 'Color', [0.85 0.45 0.15], 'LineWidth', 1.4);
    hl = [hl, h.B]; leg = [leg, {getOr(opts, 'labelB', 'run B')}];
end
S = V.stats.(m); yl = ylim(ax);
h.q = plot(ax, [S.P10 S.P10; S.P50 S.P50; S.P90 S.P90]', [0 yl(2)], 'k--', 'LineWidth', 1);
hl = [hl, h.q(1)]; leg = [leg, {sprintf('P10 / P50 / P90  %.1f / %.1f / %.1f', S.P10, S.P50, S.P90)}];
nom = S.nominal; if ~isfinite(nom), nom = S.nominalSurrogate; end
h.nom = plot(ax, [nom nom], [0 yl(2)], '-', 'Color', [0.1 0.6 0.2], 'LineWidth', 2);
hl = [hl, h.nom]; leg = [leg, {sprintf('deterministic %.1f', nom)}];
xlabel(ax, sprintf('FS 2027 dynamic points, %s', m)); ylabel(ax, 'share of samples');
title(ax, sprintf('%s: %d samples over %d factors (%s)', V.specId, V.nSamples, numel(V.factors), V.designText), 'Interpreter', 'none');
legend(ax, hl, leg, 'Location', 'northwest', 'Interpreter', 'none'); grid(ax, 'on'); hold(ax, 'off');
end

function v = getOr(s, f, d)
if isstruct(s) && isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end
