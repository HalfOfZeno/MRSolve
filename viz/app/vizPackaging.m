function H = vizPackaging(ax, S, P)
%VIZPACKAGING 3-D packaging view (MR004 dashboards, 4 Nov 2026): the frame tubes (beam-FE topology of
% structure/frameTorsionFE.m), the engine and diff CAD point clouds (chassis/partGeometry.m, team STEP, decimated
% for speed), the pedal-box keep-outs and the packaging envelopes of chassis/packagingEnvelopes.m as translucent
% labelled boxes. Envelopes that found no free space are listed in the title and their mass-table CoM is marked.
%
%   H = vizPackaging(ax, S)         frame + parts + pedal keep-outs
%   H = vizPackaging(ax, S, P)      + the envelopes
%   ax   axes ([] = a new figure)
%   S    chassis/frameStations output; S.pedalEnvMC and S.pedalEnvPedal (optional): 3 x 2 [xmin xmax; ymin ymax;
%        zmin zmax] mm, the master-cylinder and pedal keep-outs; when neither is present S.pedalEnv (the whole pedal
%        box, the field cad/exportFrameVariables writes as PEDAL_*) is drawn instead
%   P    (optional) table from packagingEnvelopes: name, size_mm, centre, lo, hi (1 x 3 each, mm), comMassTable (or
%        massTableCoM, the name the envelope CSVs carry), ... A row with NaN lo found no free space.
%   H.ax, H.frame (line), H.engine, H.diff (point clouds), H.pedal (patches), H.env (patches, placed rows of P),
%   H.labels, H.noSpace (names without free space), H.note
%
% Teaching note: the packaging envelopes are placed at the free position CLOSEST to the CoM the mass table assumed,
% so the distance each box had to move (P.shift_mm) is the CG error the layout still carries; a part with no free
% space means the frame stations, not the part, have to change (or the part must be split / reshaped).
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
if nargin < 3, P = []; end
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
H = struct('ax', ax, 'frame', [], 'engine', [], 'diff', [], 'pedal', gobjects(0), 'env', gobjects(0), ...
    'labels', gobjects(0), 'noSpace', {{}}, 'note', '');
if nargin < 2 || ~isstruct(S) || isempty(fieldnames(S))
    H.note = 'no frame stations (S)'; noData(ax, H.note, c); return
end
notes = {};
% ---- frame tubes ------------------------------------------------------------------------------------------------
try
    T = frameTorsionFE(S); nE = size(T.E, 1);
    seg = nan(3 * nE, 3); seg(1:3:end, :) = T.X(T.E(:, 1), :); seg(2:3:end, :) = T.X(T.E(:, 2), :);
    H.frame = plot3(ax, seg(:, 1), seg(:, 2), seg(:, 3), '-', 'Color', c.neutral, 'LineWidth', 1.6, 'DisplayName', sprintf('frame (%d tubes)', nE));
catch err
    notes{end + 1} = ['frame: ' err.message];
end
% ---- CAD point clouds (decimated) -------------------------------------------------------------------------------
parts = {'engine', c.front, 'engine (CAD)'; 'diff', c.rear, 'diff (CAD)'};
for k = 1:size(parts, 1)
    G = [];
    try G = partGeometry(S, parts{k, 1}); catch err, notes{end + 1} = [parts{k, 1} ': ' err.message]; end %#ok<AGROW>
    if isempty(G), notes{end + 1} = sprintf('no %s cloud', parts{k, 1}); continue, end %#ok<AGROW>
    G = G(unique(round(linspace(1, size(G, 1), min(size(G, 1), 3000)))), :);
    H.(parts{k, 1}) = scatter3(ax, G(:, 1), G(:, 2), G(:, 3), 2, parts{k, 2}, 'filled', 'MarkerFaceAlpha', 0.35, 'DisplayName', parts{k, 3});
end
% ---- pedal-box keep-outs ----------------------------------------------------------------------------------------
pk = {'pedalEnvMC', 'master cylinders', c.series(4, :); 'pedalEnvPedal', 'pedals', c.series(5, :)};
if ~isfield(S, 'pedalEnvMC') && ~isfield(S, 'pedalEnvPedal'), pk = {'pedalEnv', 'pedal box', c.series(4, :)}; end
for k = 1:size(pk, 1)
    if ~isfield(S, pk{k, 1}) || ~isequal(size(S.(pk{k, 1})), [3 2]) || any(~isfinite(S.(pk{k, 1})(:))), continue, end
    B = S.(pk{k, 1});
    H.pedal(end + 1) = drawBox(ax, B(:, 1)', B(:, 2)', pk{k, 3}, 0.12, sprintf('keep-out: %s', pk{k, 2}));
end
% ---- packaging envelopes ----------------------------------------------------------------------------------------
if istable(P) && height(P) > 0 && all(ismember({'name', 'lo', 'hi'}, P.Properties.VariableNames))
    if ~ismember('comMassTable', P.Properties.VariableNames) && ismember('massTableCoM', P.Properties.VariableNames), P.comMassTable = P.massTableCoM; end
    nm = string(P.name); hasCom = ismember('comMassTable', P.Properties.VariableNames) && size(P.comMassTable, 2) == 3;
    for i = 1:height(P)
        lo = P.lo(i, :); hi = P.hi(i, :);
        if any(~isfinite(lo)) || any(~isfinite(hi))
            H.noSpace{end + 1} = char(nm(i));
            if hasCom && all(isfinite(P.comMassTable(i, :)))
                q = P.comMassTable(i, :);
                plot3(ax, q(1), q(2), q(3), 'x', 'Color', c.warn, 'MarkerSize', 12, 'LineWidth', 2, 'HandleVisibility', 'off');
                H.labels(end + 1) = text(ax, q(1), q(2), q(3) + 30 + 45 * (numel(H.noSpace) - 1), sprintf('%s: no free space', nm(i)), 'Color', c.warn, ...
                    'FontSize', 8, 'HorizontalAlignment', 'center', 'Interpreter', 'none');
            end
            continue
        end
        ci = c.series(mod(i - 1, size(c.series, 1)) + 1, :);
        H.env(end + 1) = drawBox(ax, lo, hi, ci, 0.22, char(nm(i)));
        lab = sprintf('%s %.0fx%.0fx%.0f', nm(i), hi - lo);
        if ismember('shift_mm', P.Properties.VariableNames) && isfinite(P.shift_mm(i)), lab = sprintf('%s\nmoved %.0f mm from the mass-table CoM', lab, P.shift_mm(i)); end
        H.labels(end + 1) = text(ax, (lo(1) + hi(1)) / 2, (lo(2) + hi(2)) / 2, hi(3) + 20, lab, 'FontSize', 8, ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'Interpreter', 'none');
    end
    if ~isempty(H.noSpace) && hasCom
        plot3(ax, NaN, NaN, NaN, 'x', 'Color', c.warn, 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'mass-table CoM, no free space');
    end
elseif ~isempty(P)
    notes{end + 1} = 'P is not a packagingEnvelopes table: envelopes skipped';
end
axis(ax, 'equal', 'tight'); view(ax, 3);
lims = [xlim(ax); ylim(ax); zlim(ax)]; d = 0.06 * max(diff(lims, 1, 2));          % a little room around the frame
xlim(ax, lims(1, :) + [-d d]); ylim(ax, lims(2, :) + [-d d]); zlim(ax, lims(3, :) + [-d d]);
xlabel(ax, 'X [mm] rearward'); ylabel(ax, 'Y [mm] left'); zlabel(ax, 'Z [mm] up');
legend(ax, 'Location', 'northeastoutside', 'Interpreter', 'none');
ttl = sprintf('Packaging: %d envelopes placed, %d pedal-box keep-outs', numel(H.env), numel(H.pedal));
if ~isempty(H.noSpace), ttl = sprintf('%s; no free space: %s', ttl, strjoin(H.noSpace, ', ')); end
title(ax, ttl, 'FontWeight', 'normal', 'Interpreter', 'none');
sub = 'envelopes include their oversize; clouds decimated to <= 3000 points';
if ~isempty(notes), sub = [sub '   (' strjoin(notes, '; ') ')']; end
subtitle(ax, sub, 'FontSize', 8, 'Color', c.neutral, 'Interpreter', 'none');
H.note = strjoin(notes, '; ');
end

function h = drawBox(ax, lo, hi, col, alpha, name)
% translucent axis-aligned box lo..hi (1 x 3 each)
V = [lo(1) lo(2) lo(3); hi(1) lo(2) lo(3); hi(1) hi(2) lo(3); lo(1) hi(2) lo(3); ...
     lo(1) lo(2) hi(3); hi(1) lo(2) hi(3); hi(1) hi(2) hi(3); lo(1) hi(2) hi(3)];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
h = patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'FaceAlpha', alpha, 'EdgeColor', col, 'LineWidth', 1, 'DisplayName', name);
end

function noData(ax, msg, c)
text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral, 'Interpreter', 'none');
set(ax, 'XTick', [], 'YTick', []);
end
