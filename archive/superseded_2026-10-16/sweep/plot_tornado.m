function fig = plot_tornado(results, t_base, opts)
%PLOT_TORNADO Render sensitivity_sweep.m's results as a tornado chart:
%one horizontal bar per parameter, spanning from the lap-time delta at
%its LOW value to the lap-time delta at its HIGH value, sorted so the
%most lap-time-sensitive parameter is at the top -- the classic
%"tornado" shape (widest bars at top, narrowing going down) that gives
%this kind of chart its name.
%
%   fig = plot_tornado(results, t_base, opts)
%
%   results : output of sensitivity_sweep.m (struct array, any order --
%             this function re-sorts by impact regardless)
%   t_base  : baseline lap time [s], from sensitivity_sweep.m (used only
%             for the plot title)
%   opts    : OPTIONAL struct:
%               .title     - plot title (default auto-generated)
%               .save_path - if given, exportgraphics() the figure here
%
% HOW TO READ THIS CHART: each bar spans the full range of lap-time
% change (in seconds, relative to baseline) that parameter produced
% across its swept low/high values, with every OTHER parameter held at
% baseline. The orange circle marks the LOW-value end, the blue square
% marks the HIGH-value end -- if the orange circle is to the right of
% the blue square, that means the LOW value of the parameter was
% actually SLOWER than the high value (e.g. less front downforce (CL
% low) being slower than more front downforce (CL high) is the expected
% direction; a parameter where this flips from what you'd naively guess
% is worth a second look). A bar that sits entirely on one side of zero
% means BOTH the low and high perturbation made the car slower than
% baseline -- watch for this on parameters with a genuine interior
% optimum (e.g. LLTD_front, which trades off understeer vs. oversteer
% rather than "more is always better"). The bar's WIDTH (not which side
% it's on) is what determines a parameter's rank in the chart -- that
% width is exactly sensitivity_sweep.m's `impact` column, sorted
% descending top-to-bottom.
%
% See also: sensitivity_sweep.m.

if nargin < 3 || isempty(opts)
    opts = struct();
end
if ~isfield(opts, 'title') || isempty(opts.title)
    opts.title = sprintf('Lap-time sensitivity tornado chart (baseline = %.3f s)', t_base);
end

% Sort ascending by impact so the plot (drawn bottom-to-top) ends up
% with the biggest bar at the TOP, matching tornado-chart convention.
[~, order] = sort([results.impact], 'ascend');
results = results(order);
n = numel(results);

names   = {results.name};
dt_low  = [results.dt_low];
dt_high = [results.dt_high];

bar_left  = min(dt_low, dt_high);
bar_right = max(dt_low, dt_high);

fig = figure('Color', 'w', 'Position', [100 100 900 max(320, 42*n + 140)]);
hold on;

for i = 1:n
    y = i;
    plot([bar_left(i), bar_right(i)], [y, y], '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 6);
end
h_low  = plot(dt_low,  1:n, 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.85 0.45 0.20], 'MarkerEdgeColor', 'k');
h_high = plot(dt_high, 1:n, 's', 'MarkerSize', 8, 'MarkerFaceColor', [0.20 0.45 0.75], 'MarkerEdgeColor', 'k');

xline(0, 'k-', 'LineWidth', 1.2);
yticks(1:n);
yticklabels(names);
ylim([0.3, n+0.7]);
xlabel('Lap time change from baseline [s]  (negative = faster)');
title(opts.title, 'Interpreter', 'none');
grid on; box on;
legend([h_low, h_high], {'Low-value perturbation', 'High-value perturbation'}, ...
    'Location', 'southoutside', 'Orientation', 'horizontal');
hold off;

if isfield(opts, 'save_path') && ~isempty(opts.save_path)
    exportgraphics(fig, opts.save_path, 'Resolution', 150);
end

end
