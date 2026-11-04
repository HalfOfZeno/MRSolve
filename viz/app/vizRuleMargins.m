function H = vizRuleMargins(ax, T)
%VIZRULEMARGINS Slack of every frame gate / packaging row of rules/checkFrameRules.m as a horizontal bar (MR004
% dashboards, 4 Nov 2026): how far the value sits inside (> 0) or outside (< 0) the rule limit, signed by the
% row's sense, with the row's design margin + build tolerance drawn as a darker inset from zero. Pass rows green,
% fail rows red, tightest rows on top; info rows are omitted.
%
%   H = vizRuleMargins(ax, T)
%   ax   axes ([] = a new figure)
%   T    checkFrameRules(S).table (a checkFrameRules struct is accepted too): rule, check, value, limit (text:
%        '25', '[-20 10]', 'NaN', or numeric), sense ('>=' | '<=' | '<' | 'in' | 'info'), pass, kind ('gate' |
%        'pack' | 'info'), note, margin (optional, 0 when absent)
%   H.ax, H.bars, H.margins (patches, plot order), H.rows (table: row of T, rule, check, slack, margin, pass),
%   H.note
%
% Slack: '>=' value - limit; '<=' / '<' limit - value; 'in' the nearer edge of [lo hi]. The x axis is signed-log
% (sign(s) log10(1 + |s|)) because the rows mix mm and deg from 0.001 to 1000; the numbers are printed on the bars.
%
% Teaching note: a row passes only when its slack covers the darker inset (the margin), so the useful number is the
% bar beyond the inset - that is the room left for the CAD to drift. A long bar is not "good", it is mass or space
% the layout is not using: the tightest rows on top are the ones that drive the frame stations.
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
H = struct('ax', ax, 'bars', gobjects(0), 'margins', gobjects(0), 'rows', table(), 'note', '');
if nargin >= 2 && isstruct(T) && isfield(T, 'table'), T = T.table; end
need = {'value', 'limit', 'sense'};
if nargin < 2 || ~istable(T) || height(T) == 0 || ~all(ismember(need, T.Properties.VariableNames))
    H.note = 'no rule table (checkFrameRules(S).table)'; noData(ax, H.note, c); return
end
n = height(T); v = T.Properties.VariableNames;
sense = string(T.sense); kind = repmat("gate", n, 1); if ismember('kind', v), kind = string(T.kind); end
rule = strings(n, 1); if ismember('rule', v), rule = string(T.rule); end
chk = strings(n, 1); if ismember('check', v), chk = string(T.check); end
mar = zeros(n, 1); if ismember('margin', v), mar = double(T.margin); mar(~isfinite(mar)) = 0; end
val = double(T.value);
slack = nan(n, 1);
for k = 1:n
    L = parseLimit(T.limit(k, :));
    switch sense(k)
        case ">=", if isscalar(L), slack(k) = val(k) - L; end
        case {"<=", "<"}, if isscalar(L), slack(k) = L - val(k); end
        case "in", if numel(L) == 2, slack(k) = min(val(k) - L(1), L(2) - val(k)); end
    end
end
pass = slack >= mar - 1e-6;
if ismember('pass', v), pass = logical(T.pass); end
use = kind ~= "info" & sense ~= "info" & isfinite(slack);
nInfo = nnz(kind == "info" | sense == "info"); nBad = nnz(~use & ~(kind == "info" | sense == "info"));
if ~any(use)
    H.note = 'no gate / packaging rows with a finite value and limit'; noData(ax, H.note, c); return
end
r = find(use);
[~, o] = sortrows([double(pass(r)), slack(r) - mar(r)], [1 2]); r = r(o);        % fails first, then least spare slack
H.rows = table(r, rule(r), chk(r), slack(r), mar(r), pass(r), 'VariableNames', {'row', 'rule', 'check', 'slack', 'margin', 'pass'});
f = @(s) sign(s) .* log10(1 + abs(s));
hgt = 0.7; nR = numel(r);
for i = 1:nR
    k = r(i); y = i;
    if pass(k), col = c.ok; else, col = c.warn; end
    x1 = f(slack(k));
    H.bars(end + 1) = patch(ax, [0 x1 x1 0], y + hgt / 2 * [-1 -1 1 1], col, 'FaceAlpha', 0.55, 'EdgeColor', col, 'HandleVisibility', 'off');
    if mar(k) > 0
        xm = f(mar(k));
        H.margins(end + 1) = patch(ax, [0 xm xm 0], y + hgt / 4 * [-1 -1 1 1], col * 0.55, 'FaceAlpha', 0.95, 'EdgeColor', col * 0.4, 'HandleVisibility', 'off');
    end
    if x1 >= 0, ha = 'left'; else, ha = 'right'; end
    text(ax, x1, y, sprintf(' %.3g (margin %.2g) ', slack(k), mar(k)), 'HorizontalAlignment', ha, 'FontSize', 7, 'Color', c.neutral);
end
xline(ax, 0, '-', 'Color', c.neutral, 'LineWidth', 1, 'HandleVisibility', 'off');
% legend proxies
patch(ax, NaN, NaN, c.ok, 'FaceAlpha', 0.55, 'EdgeColor', c.ok, 'DisplayName', 'pass: slack to the rule limit');
patch(ax, NaN, NaN, c.warn, 'FaceAlpha', 0.55, 'EdgeColor', c.warn, 'DisplayName', 'fail');
patch(ax, NaN, NaN, c.ok * 0.55, 'FaceAlpha', 0.95, 'EdgeColor', c.ok * 0.4, 'DisplayName', 'design margin + build tolerance');
legend(ax, 'Location', 'southoutside', 'Orientation', 'horizontal', 'FontSize', 7);
lab = arrayfun(@(i) shorten(char(rule(r(i)) + "  " + chk(r(i))), 56), (1:nR)', 'UniformOutput', false);
set(ax, 'YTick', 1:nR, 'YTickLabel', lab, 'YDir', 'reverse', 'TickLabelInterpreter', 'none', 'FontSize', 7);
xs = f([slack(r); mar(r); 0]); xl = [min(xs) max(xs)]; pad = 0.25 * max(diff(xl), 1);
xlim(ax, [min(xl(1), 0) - pad, xl(2) + 1.6 * pad]); ylim(ax, [0.3, nR + 0.7]);
tk = [-1000 -100 -10 -1 0 1 10 100 1000]; tk = tk(f(tk) >= xl(1) - pad & f(tk) <= xl(2) + 1.6 * pad);
set(ax, 'XTick', f(tk), 'XTickLabel', compose('%g', tk));
xlabel(ax, 'slack to the rule limit [mm or deg, signed-log axis]   (> 0 inside the limit)', 'FontSize', 8);
ttl = sprintf('Frame rule slack: %d gate / %d packaging rows, %d failing', nnz(kind(r) == "gate"), nnz(kind(r) == "pack"), nnz(~pass(r)));
title(ax, ttl, 'FontWeight', 'normal', 'FontSize', 9);
sub = sprintf('%d info rows omitted', nInfo);
if nBad > 0, sub = sprintf('%s; %d rows without a finite value / limit omitted', sub, nBad); end
subtitle(ax, sub, 'FontSize', 7, 'Color', c.neutral);
end

function L = parseLimit(x)
% limit cell / string / char ('25', '[-20 10]', 'NaN', '-0.001') or numeric -> numeric row vector ([] if none)
if iscell(x), x = x{1}; end
if isnumeric(x) || islogical(x), L = double(x(:))'; if isempty(L) || any(isnan(L)), L = []; end, return, end
s = char(string(x));
tok = regexp(s, '[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?|[-+]?(?:Inf|NaN)', 'match', 'ignorecase');
L = str2double(tok);
if isempty(L) || any(isnan(L)), L = []; end
end

function s = shorten(s, n)
if numel(s) > n, s = [s(1:n - 1) '.']; end
end

function noData(ax, msg, c)
text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral, 'Interpreter', 'none');
set(ax, 'XTick', [], 'YTick', []);
end
