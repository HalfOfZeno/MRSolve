function h = vizIeLayout(ax, V, view, opts)
%VIZIELAYOUT Intake / exhaust capsules on the frame skeleton and the engine, side or top view (18 Nov 2026, SHADOW;
% merge to viz/app).
%
%   h = vizIeLayout(ax, V, 'side' | 'top')        V = viewIntakeExhaust payload
%   h = vizIeLayout(ax, V, view, opts)            opts.runner '200' (default) | '230': which throttle-stack variant
% Side view: seen from the car's left (X rearward to the right, Z up), with the surface-envelope plane behind the main
% hoop (FS 2027 T 1.1.18 / CV 1.3.1) and the CV 1.3.2 height. Top view: from above (Y left is drawn downward, so the
% picture is a true plan view). Intake blue, exhaust orange, frame and engine grey. Draws only.
if nargin < 4, opts = struct(); end
runner = '200'; if isfield(opts, 'runner'), runner = char(opts.runner); end
cI = [0.20 0.45 0.75]; cE = [0.85 0.45 0.15]; cF = [0.40 0.42 0.46]; cG = [0.86 0.87 0.89];
side = strcmpi(view, 'side');
cla(ax, 'reset'); hold(ax, 'on');
w = warning('off', 'MATLAB:polyshape:repairedBySimplify'); c0 = onCleanup(@() warning(w));
if side, eng = V.engine.side; fy = V.frame.Z; else, eng = V.engine.top; fy = V.frame.Y; end
h.engine = patch(ax, eng(:, 1), eng(:, 2), cG, 'EdgeColor', [0.7 0.7 0.72], 'DisplayName', 'engine (hull of the CAD cloud)');
h.frame = plot(ax, V.frame.X, fy, '-', 'Color', cF, 'LineWidth', 1.1, 'DisplayName', 'frame tube centre-lines');
a = linspace(0, 2 * pi, 73); t = V.tyre;
if side
    plot(ax, t.xc + t.R * cos(a), t.zc + t.R * sin(a), ':', 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off');
else
    for s = [-1 1], plot(ax, t.xc + t.R * [-1 1 1 -1 -1], s * t.yc + 95 * [-1 -1 1 1 -1], ':', 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off'); end
end
it = V.items(~strcmp({V.items.variant}, setdiff({'200', '230'}, runner)));
h.intake = []; h.exhaust = [];
for k = 1:numel(it)
    if side, v = it(k).side; else, v = it(k).top; end
    isI = strcmp(it(k).kind, 'intake'); c = cE; if isI, c = cI; end
    p = plot(ax, polyshape(v), 'FaceColor', c, 'FaceAlpha', 0.45, 'EdgeColor', c, 'LineWidth', 0.8, 'HandleVisibility', 'off');
    if isI, h.intake = [h.intake p]; else, h.exhaust = [h.exhaust p]; end
end
if ~isempty(h.intake), set(h.intake(1), 'HandleVisibility', 'on', 'DisplayName', 'intake'); end
if ~isempty(h.exhaust), set(h.exhaust(1), 'HandleVisibility', 'on', 'DisplayName', 'exhaust'); end
key = {'plenum', 'plenum'; 'filter F1', 'filter'; 'throttle body', 'throttle'; 'muffler', 'muffler'; 'runner 1', 'runners'; ...
    'primary 1', 'primaries'; 'tail', 'tail'};
for q = 1:size(key, 1)
    k = find(contains({it.name}, key{q, 1}), 1); if isempty(k), continue, end
    if ~side && strcmp(key{q, 2}, 'throttle'), continue, end      % hidden under the plenum label in the plan view
    if side, c = it(k).cSide; else, c = it(k).cTop; end
    text(ax, c(1), c(2), key{q, 2}, 'FontSize', 8, 'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1], 'Margin', 1, 'Clipping', 'on');
end
if side
    L = V.env.line;
    h.env = plot(ax, L(:, 1), L(:, 2), 'k--', 'LineWidth', 1.3, 'DisplayName', ['surface-envelope plane (' V.env.rule ')']);
    yline(ax, V.zMinRule_mm, ':', sprintf('CV 1.3.2: intake above %g mm', V.zMinRule_mm), 'Color', [0.3 0.3 0.3], ...
        'LabelHorizontalAlignment', 'right', 'FontSize', 8, 'HandleVisibility', 'off');
    yline(ax, 0, '-', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
    xlim(ax, [950 2150]); ylim(ax, [-20 1400]);
    xlabel(ax, 'X (mm, rearward from the front axle)'); ylabel(ax, 'Z (mm, up from the ground)');
    title(ax, sprintf('Side view from the left, runner %s mm', runner), 'FontWeight', 'normal');
else
    ax.YDir = 'reverse';
    xlim(ax, [950 2150]); ylim(ax, [-720 720]);
    xlabel(ax, 'X (mm, rearward from the front axle)'); ylabel(ax, 'Y (mm, left of the centre-line; left is down)');
    title(ax, 'Top view from above', 'FontWeight', 'normal');
end
daspect(ax, [1 1 1]); grid(ax, 'on'); box(ax, 'on');
legend(ax, 'Location', 'southoutside', 'NumColumns', 2, 'Interpreter', 'none', 'FontSize', 8);
hold(ax, 'off');
end
