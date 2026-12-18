function h = vizIeMargins(ax, V, opts)
%VIZIEMARGINS Smallest margin of each intake / exhaust capsule to a frame tube, as sorted bars (18 Nov 2026, SHADOW;
% merge to viz/app).
%
%   h = vizIeMargins(ax, V)            V = viewIntakeExhaust payload
%   h = vizIeMargins(ax, V, opts)      opts.runner '200' (default) | '230'; opts.xMax bar axis limit, mm (default 120)
% Margin = gap to the tube surface minus the required clearance (15 mm + 3.2 mm intake, 15 mm + 4.0 mm exhaust). Zero is
% the requirement. Bars longer than the axis are cut and carry their value. Each bar names the nearest tube. Draws only.
if nargin < 3, opts = struct(); end
runner = '200'; if isfield(opts, 'runner'), runner = char(opts.runner); end
xMax = 120; if isfield(opts, 'xMax'), xMax = opts.xMax; end
cI = [0.20 0.45 0.75]; cE = [0.85 0.45 0.15];
it = V.items(~strcmp({V.items.variant}, setdiff({'200', '230'}, runner)));
[m, o] = sort([it.margin_mm], 'descend'); it = it(o); n = numel(it);
cla(ax, 'reset'); hold(ax, 'on');
isI = strcmp({it.kind}, 'intake');
h.bar = barh(ax, 1:n, min(m, xMax), 0.7, 'FaceColor', 'flat', 'EdgeColor', 'none');
h.bar.CData = repmat(cE, n, 1); h.bar.CData(isI, :) = repmat(cI, nnz(isI), 1);
for k = 1:n
    s = sprintf(' %+.1f  %s', m(k), it(k).member); if m(k) > xMax, s = [' >' s(2:end)]; end
    text(ax, max(min(m(k), xMax), 0), k, s, 'FontSize', 8, 'VerticalAlignment', 'middle', 'Interpreter', 'none');
end
xline(ax, 0, 'k-', 'LineWidth', 1.2);
h.leg = [patch(ax, NaN, NaN, cI, 'EdgeColor', 'none'), patch(ax, NaN, NaN, cE, 'EdgeColor', 'none')];
legend(ax, h.leg, {sprintf('intake (15 + %.1f mm required)', V.tol.intake_mm), sprintf('exhaust (15 + %.1f mm required)', V.tol.exhaust_mm)}, ...
    'Location', 'southeast');
ax.YTick = 1:n; ax.YTickLabel = regexprep({it.name}, '^(INT|EXH) ', ''); ax.TickLabelInterpreter = 'none';
xlim(ax, [min(-5, min(m) - 5), xMax * 1.45]); ylim(ax, [0.3 n + 0.7]);
xlabel(ax, 'margin to the nearest frame tube after the required clearance (mm); label = margin and tube');
title(ax, sprintf('Frame margins per capsule, runner %s mm (tightest at the top)', runner), 'FontWeight', 'normal');
grid(ax, 'on'); ax.YGrid = 'off'; hold(ax, 'off');
end
