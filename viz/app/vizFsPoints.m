function H = vizFsPoints(ax, per, eff)
%VIZFSPOINTS Formula Student 2027 dynamic-event points (MR004 dashboards, 4 Nov 2026): one stacked bar per event -
% the finishing floor Pmin and the performance points above it - against its maximum (ghost bar), plus Efficiency,
% with the total in the title. Points above Pmax (fsScore2027 leaves the formula uncapped below Tmin) are drawn as
% a light segment above the cap and are NOT counted in the total (A 1.2.8 caps the official score).
%
%   H = vizFsPoints(ax, per)            no efficiency
%   H = vizFsPoints(ax, per, eff)
%   ax    axes ([] = a new figure)
%   per   1 x 4 or n x 4 event points [accel skidpad autocross endurance], the 2nd output of
%         [P, per] = scoring/fsScore2027(T, Tmin). n > 1 rows (e.g. robustness samples): the bars show the mean and
%         whiskers the min..max.
%   eff   struct .points (75 max), .EF and .EFmin (scoring/fsEfficiency2027.m), or [] (Efficiency not scored)
%   H.ax, H.ghost, H.bars (1 x 3 stacked bar: floor | performance | above Pmax), H.whisker, H.labels,
%   H.points (1 x 5 capped points, NaN = not scored), H.total, H.max
%
% Maxima (FS Rules 2027 D 9): accel 50, skidpad 50, autocross 100, endurance 250 (Pmin 5 / 5 / 10 / 10 %), efficiency 75.
%
% Teaching note: the score is quadratic in ((Tmax - T) / (Tmax - Tmin)), so a second gained near Tmin is worth more
% than a second gained near Tmax, and Endurance alone is 250 of the 450 time-scored points - finishing it
% (reliability, cooling, fuel) is worth more than any single-lap gain. Efficiency needs both a fast and a frugal
% Endurance (EF = T^2 E): pace bought with fuel can lose more here than it wins on the clock.
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
if nargin < 3, eff = []; end
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
names = {'Accel', 'Skidpad', 'Autocross', 'Endurance', 'Efficiency'};
Pmax = [50 50 100 250 75]; Pmin = [0.05 0.05 0.1 0.1 0] .* Pmax;
H = struct('ax', ax, 'ghost', [], 'bars', [], 'whisker', [], 'labels', gobjects(0), 'points', nan(1, 5), 'total', NaN, 'max', NaN, 'note', '');
havePer = nargin >= 2 && isnumeric(per) && ~isempty(per) && mod(numel(per), 4) == 0;
if havePer, per = reshape(per, [], 4); end
haveEff = isstruct(eff) && isfield(eff, 'points') && ~isempty(eff.points) && any(isfinite(eff.points(:)));
nSamp = 1;
if havePer, nSamp = size(per, 1); end
if haveEff, nSamp = max(nSamp, numel(eff.points)); end
if ~havePer && ~haveEff
    H.note = 'no event points (fsScore2027 per)'; noData(ax, H.note, c); return
end
p = nan(1, 5); lo = nan(1, 5); hi = nan(1, 5);
if havePer, p(1:4) = mean(per, 1, 'omitnan'); lo(1:4) = min(per, [], 1); hi(1:4) = max(per, [], 1); end
if haveEff, e = eff.points(:)'; p(5) = mean(e, 'omitnan'); lo(5) = min(e); hi(5) = max(e); end
have = isfinite(p);
pc = min(p, Pmax);                                              % capped, the competition prediction
floor_ = min(Pmin, pc); perf = max(pc - floor_, 0); over = max(p - Pmax, 0);
floor_(~have) = 0; perf(~have) = 0; over(~have) = 0;
X = categorical(names, names);
H.ghost = bar(ax, X, Pmax, 0.62, 'FaceColor', c.neutral, 'FaceAlpha', 0.15, 'EdgeColor', c.neutral, 'DisplayName', 'max');
H.bars = bar(ax, X, [floor_; perf; over]', 0.42, 'stacked', 'EdgeColor', 'none');
H.bars(1).FaceColor = c.neutral; H.bars(1).DisplayName = 'Pmin (finishing floor)';
H.bars(2).FaceColor = c.accent;  H.bars(2).DisplayName = 'performance points';
H.bars(3).FaceColor = c.ok; H.bars(3).FaceAlpha = 0.35;
H.bars(3).DisplayName = 'above Pmax (uncapped, not counted)';
if ~any(over > 0), H.bars(3).HandleVisibility = 'off'; end
if any(hi - lo > 1e-9 & have)
    k = find(have & hi - lo > 1e-9);
    H.whisker = errorbar(ax, k, p(k), p(k) - lo(k), hi(k) - p(k), 'LineStyle', 'none', 'Color', c.rear, 'LineWidth', 1.2, 'CapSize', 8, ...
        'DisplayName', sprintf('min..max over %d samples', nSamp));
end
for k = find(have)
    s = sprintf('%.1f', pc(k));
    if over(k) > 0, s = sprintf('%s (+%.1f)', s, over(k)); end
    if k == 5 && haveEff && all(isfield(eff, {'EF', 'EFmin'})) && ~isempty(eff.EF) && ~isempty(eff.EFmin)
        s = sprintf('%s\nEF/EFmin %.2f', s, mean(eff.EF(:), 'omitnan') / eff.EFmin(1));
    end
    H.labels(end + 1) = text(ax, k, max(p(k), hi(k)), s, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8);
end
for k = find(~have)
    H.labels(end + 1) = text(ax, k, 5, 'not scored', 'HorizontalAlignment', 'left', 'FontSize', 8, 'Color', c.neutral, 'Rotation', 90);
end
ylim(ax, [0, 1.15 * max([Pmax, p(have), hi(have)])]);
ylabel(ax, 'points');
H.points = pc; H.points(~have) = NaN; H.total = sum(pc(have)); H.max = sum(Pmax(have));
ttl = sprintf('FS 2027 dynamic points: %.1f of %d', H.total, H.max);
if ~have(5), ttl = sprintf('%s (Efficiency not scored, +75 available)', ttl); end
title(ax, ttl, 'FontWeight', 'normal');
sub = 'grey = Pmin for finishing, accent = performance above it (D 9.1.1)';
if nSamp > 1, sub = sprintf('%s; bars = mean of %d samples', sub, nSamp); end
subtitle(ax, sub, 'FontSize', 8, 'Color', c.neutral);
legend(ax, 'Location', 'northwest');
end

function noData(ax, msg, c)
text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral, 'Interpreter', 'none');
set(ax, 'XTick', [], 'YTick', []);
end
