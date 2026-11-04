function H = vizWheelHop(ax, res)
%VIZWHEELHOP Time traces of the tyre load and the unsprung travel of each corner from the 7-DOF + unsprung transient
% model (MR004 dashboards, 4 Nov 2026): Fz on the left axis (solid), the unsprung heave zu on the right axis
% (dotted), lift-off instants (Fz <= 0) marked on the zero line. Without zu states the model has rigid unsprung
% masses: Fz only, with a note.
%
%   H = vizWheelHop(ax, res)
%   ax   axes ([] = a new figure)
%   res.t           n x 1 time [s]
%   res.x           n x nStates states (nStates x n accepted), names from transientStateNames() or res.stateNames
%                   (cellstr override); unsprung heave 'zu_FL' 'zu_FR' 'zu_RL' 'zu_RR' [m], rates 'zudot_*' [m/s]
%   res.out.Fz      n x 4 tyre load [N] (FL FR RL RR; 4 x n accepted; res.Fz used when res.out.Fz is absent)
%   H.ax, H.fz (4 lines), H.zu (4 lines, empty when rigid), H.lift (lift-off markers), H.minFz_N (1 x 4),
%   H.unloadedPct (1 x 4, % of time with Fz <= 0), H.zuRange_mm (1 x 4 peak-to-peak), H.rigid, H.note
%
% Teaching note: grip only exists while Fz > 0, and the tyre's grip per newton falls with load variation (load
% sensitivity), so a corner that oscillates at the wheel-hop frequency loses mean grip even when it never leaves
% the ground. A large zu swing with deep Fz troughs points at damping (the high-speed damper circuit) or unsprung
% mass (see vizUnsprung); a trough without zu motion points at the body (roll / pitch load transfer) instead.
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
H = struct('ax', ax, 'fz', gobjects(0), 'zu', gobjects(0), 'lift', [], 'minFz_N', nan(1, 4), 'unloadedPct', nan(1, 4), ...
    'zuRange_mm', nan(1, 4), 'rigid', true, 'note', '');
if nargin < 2 || ~isstruct(res) || ~isfield(res, 't') || isempty(res.t)
    H.note = 'no transient result (res.t)'; noData(ax, H.note, c); return
end
t = res.t(:); n = numel(t);
Fz = [];
if isfield(res, 'out') && isstruct(res.out) && isfield(res.out, 'Fz'), Fz = res.out.Fz;
elseif isfield(res, 'Fz'), Fz = res.Fz; end
Fz = orient(Fz, n, 4);
% unsprung states
zu = []; notes = {};
if isfield(res, 'x') && ~isempty(res.x)
    if isfield(res, 'stateNames') && ~isempty(res.stateNames), nm = cellstr(res.stateNames); else, nm = transientStateNames(); end
    x = orient(res.x, n, numel(nm));
    if isempty(x), notes{end + 1} = sprintf('res.x is not n x %d (state names): states ignored', numel(nm));
    else
        [tf, j] = ismember({'zu_FL', 'zu_FR', 'zu_RL', 'zu_RR'}, nm);
        if all(tf), zu = x(:, j); end
    end
end
H.rigid = isempty(zu);
if isempty(Fz) && H.rigid
    H.note = 'no tyre loads (res.out.Fz) and no unsprung states'; noData(ax, H.note, c); return
end
cn = {'FL', 'FR', 'RL', 'RR'}; col = [c.front; c.frontR; c.rear; c.rearR];
if ~H.rigid, yyaxis(ax, 'left'); end
if ~isempty(Fz)
    for k = 1:4
        H.fz(k) = plot(ax, t, Fz(:, k), '-', 'Color', col(k, :), 'LineWidth', 1.4, 'DisplayName', sprintf('Fz %s', cn{k}));
    end
    yline(ax, 0, '-', 'Color', c.neutral, 'HandleVisibility', 'off');
    off = Fz <= 0;
    H.minFz_N = min(Fz, [], 1); H.unloadedPct = 100 * mean(off, 1);
    if any(off(:))
        [i, ~] = find(off);
        H.lift = plot(ax, t(i), zeros(numel(i), 1), 'v', 'Color', c.warn, 'MarkerFaceColor', c.warn, 'MarkerSize', 5, 'DisplayName', 'lift-off (Fz <= 0)');
    end
    ylabel(ax, 'tyre load Fz [N]');
    if ~H.rigid, ax.YColor = c.front; end
else
    notes{end + 1} = 'no tyre loads (res.out.Fz)';
end
if ~H.rigid
    yyaxis(ax, 'right');
    for k = 1:4
        H.zu(k) = plot(ax, t, 1000 * zu(:, k), ':', 'Color', col(k, :), 'LineWidth', 1.2, 'Marker', 'none', 'DisplayName', sprintf('zu %s', cn{k}));
    end
    ylabel(ax, 'unsprung heave zu [mm]'); ax.YColor = c.rear;
    H.zuRange_mm = 1000 * (max(zu, [], 1) - min(zu, [], 1));
    yyaxis(ax, 'left');
else
    notes{end + 1} = 'rigid unsprung model (no zu_* states): tyre load only';
end
xlabel(ax, 'time [s]'); xlim(ax, [t(1), max(t(end), t(1) + eps)]);
legend(ax, 'Location', 'eastoutside', 'NumColumns', 1);
if ~isempty(Fz)
    ttl = sprintf('Wheel hop: min Fz %s N', strjoin(compose('%s %.0f', string(cn'), H.minFz_N'), ' / '));
    if any(H.unloadedPct > 0), ttl = sprintf('%s; unloaded %s %% of the time', ttl, strjoin(compose('%.1f', H.unloadedPct'), ' / ')); end
else
    ttl = 'Wheel hop: unsprung travel only';
end
title(ax, ttl, 'FontWeight', 'normal');
sub = '';
if ~H.rigid, sub = sprintf('zu peak-to-peak %s mm', strjoin(compose('%.1f', H.zuRange_mm'), ' / ')); end
if ~isempty(notes), sub = strtrim([sub '   ' strjoin(notes, '; ')]); end
if ~isempty(sub), subtitle(ax, sub, 'FontSize', 8, 'Color', c.neutral, 'Interpreter', 'none'); end
H.note = strjoin(notes, '; ');
end

function A = orient(A, n, m)
% A as n x m (accepts m x n); [] when it is neither
if isempty(A), A = []; return, end
if size(A, 1) == n && size(A, 2) >= m, A = A(:, 1:m);
elseif size(A, 2) == n && size(A, 1) >= m, A = A(1:m, :).';
else, A = [];
end
end

function noData(ax, msg, c)
text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral, 'Interpreter', 'none');
set(ax, 'XTick', [], 'YTick', []);
end
