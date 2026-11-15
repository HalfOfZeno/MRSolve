function h = vizScoreEvents(ax, V, opts)
%VIZSCOREEVENTS FS 2027 dynamic-event points of a score view (viewScore) as grouped bars (dashboard M1, 15 Nov 2026).
%
%   h = vizScoreEvents(ax, V)          V = viewScore payload
%   h = vizScoreEvents(ax, V, opts)    .compare (a second view, drawn beside), .stretch (true: stretch-benchmark markers),
%                                      .labelA / .labelB (legend text)
% Per event: capped points (solid, the competition prediction) and uncapped (outline, what the optimiser ranks on),
% the event maximum Pmax (black tick) and, with .stretch, the capped points against the stretch benchmark (diamond).
% Draws only; no file or solver call.
if nargin < 3, opts = struct(); end
B = getOr(opts, 'compare', []); showStretch = getOr(opts, 'stretch', true);
cla(ax, 'reset'); hold(ax, 'on');
names = {V.events.name}; n = numel(names); x = 1:n;
w = 0.36; if isempty(B), dx = 0; else, dx = w / 2 + 0.02; end
h = struct();
h.capA = bar(ax, x - dx, [V.events.pointsCapped], w, 'FaceColor', [0.20 0.45 0.75], 'EdgeColor', 'none');
h.uncA = bar(ax, x - dx, [V.events.pointsUncapped], w, 'FaceColor', 'none', 'EdgeColor', [0.20 0.45 0.75], 'LineWidth', 1.2);
leg = {sprintf('%s capped', getOr(opts, 'labelA', 'run A')), 'uncapped'}; hl = [h.capA, h.uncA];
if ~isempty(B)
    h.capB = bar(ax, x + dx, [B.events.pointsCapped], w, 'FaceColor', [0.85 0.45 0.15], 'EdgeColor', 'none');
    h.uncB = bar(ax, x + dx, [B.events.pointsUncapped], w, 'FaceColor', 'none', 'EdgeColor', [0.85 0.45 0.15], 'LineWidth', 1.2);
    leg = [leg, {sprintf('%s capped', getOr(opts, 'labelB', 'run B')), 'uncapped'}]; hl = [hl, h.capB, h.uncB];
end
Pmax = [V.events.Pmax];
h.pmax = plot(ax, [x - 0.45; x + 0.45], [Pmax; Pmax], 'k-', 'LineWidth', 1.5);
hl = [hl, h.pmax(1)]; leg = [leg, {'event maximum'}];
if showStretch
    h.stretch = plot(ax, x - dx, [V.events.stretchPointsCapped], 'd', 'MarkerFaceColor', [0.3 0.3 0.3], 'MarkerEdgeColor', 'none');
    hl = [hl, h.stretch]; leg = [leg, {'vs stretch benchmark'}];
end
ax.XTick = x; ax.XTickLabel = names; ylabel(ax, 'points');
title(ax, sprintf('%s: %.1f capped / %.1f uncapped of %g', V.specId, V.totals.capped, V.totals.uncapped, V.totals.PmaxDynamic), ...
    'Interpreter', 'none');
legend(ax, hl, leg, 'Location', 'northwest', 'Interpreter', 'none');
grid(ax, 'on'); hold(ax, 'off');
end

function v = getOr(s, f, d)
if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end
end
