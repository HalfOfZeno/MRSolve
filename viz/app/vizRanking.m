function H = vizRanking(ax, ranking, opts)
%VIZRANKING The ranking chart: dynamic-event points at stake per geometry
% quantity (opt/rankingStudy.m), as horizontal bars stacked by event
% (skidpad / autocross / endurance share of the swing from the worst to
% the best value in the realistic FSAE range), with the naive number -
% the swing with the roll-stiffness split left fixed - as an outline, so
% the chart says both what the geometry itself is worth and how much a
% re-tuned LLTD would hide.
%
%   H = vizRanking(ax, ranking)            ranking = rankingStudy output (table)
%   H = vizRanking(ax, rankingFile)        a .mat written by rankingStudy
%   H = vizRanking(ax, ranking, opts)      opts.title
if nargin < 3 || isempty(opts), opts = struct(); end
if ischar(ranking) || isstring(ranking), S = load(ranking); ranking = S.ranking; end
c = vizColors();
n = height(ranking);
[~, order] = sort(ranking.PointsAtStake, 'ascend');          % biggest on top
R = ranking(order, :);
shares = [R.Skidpad, R.Autocross, R.Endurance];
shares(~isfinite(shares)) = 0;
cla(ax, 'reset'); hold(ax, 'on');
y = 1:n;
hb = barh(ax, y, shares, 'stacked', 'BarWidth', 0.62, 'EdgeColor', 'none');
cols = [0.30 0.80 0.45; c.front; c.rear];
for k = 1:3, hb(k).FaceColor = cols(k, :); end
hf = barh(ax, y, R.PointsAtStakeFixedLLTD, 'BarWidth', 0.62, 'FaceColor', 'none', 'EdgeColor', c.neutral, 'LineWidth', 1.2, 'LineStyle', '--');
xmax = max([R.PointsAtStake; R.PointsAtStakeFixedLLTD; 1]);
for k = 1:n
    text(ax, max(R.PointsAtStake(k), R.PointsAtStakeFixedLLTD(k)) + 0.015 * xmax, y(k), ...
        sprintf('%.2f pts   (optimum %s)', R.PointsAtStake(k), fmtOpt(R.Optimum(k), R.LTSField{k})), 'VerticalAlignment', 'middle', 'FontSize', 9);
end
set(ax, 'YTick', y, 'YTickLabel', R.Quantity, 'YLim', [0.3, n + 0.7], 'XLim', [0, xmax * 1.45]);
grid(ax, 'on'); ax.GridAlpha = 0.15; box(ax, 'off');
xlabel(ax, 'dynamic-event points at stake across the realistic range  (winner = 5 % faster than this car)');
legend(ax, [hb, hf], {'Skidpad', 'Autocross', 'Endurance', 'with LLTD left fixed'}, 'Location', 'southeast');
ttl = getfield_or(opts, 'title', 'What the geometry is worth: points at stake per quantity (LLTD re-tuned at every point)');
title(ax, ttl, 'FontWeight', 'normal');
ud = ranking.Properties.UserData;
if isstruct(ud) && isfield(ud, 'date')
    subtitle(ax, sprintf('rankingStudy %s%s, baseline skidpad / autocross / endurance %.2f / %.2f / %.0f s', ud.date, ternary(getfield_or(ud, 'quick', false), ' (quick)', ''), ud.baselineTimes_s), 'FontSize', 8);
end
H = struct('ax', ax, 'bars', hb, 'fixed', hf, 'table', R);
end

function s = fmtOpt(v, field)
if contains(field, '_m') && ~contains(field, 'deg'), s = sprintf('%.0f mm', 1000 * v);
elseif contains(field, 'LLTD'), s = sprintf('%.0f %% front', 100 * v);
else, s = sprintf('%.2f', v); end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
