function H = vizWheelHop(ax, res)
%VIZWHEELHOP Time traces of the tyre load and the unsprung travel of each corner from the 7-DOF + unsprung transient
% model (MR004 dashboards, 4 Nov 2026): Fz on the left axis (solid), the unsprung heave zu on the right axis
% (dotted), lift-off instants (Fz <= 0) marked on the zero line. Without zu states the model has rigid unsprung
% masses: Fz only, with a note.
%
%   H = vizWheelHop(ax, res)
%   ax   axes ([] = a new figure)
%   res  a maneuverSim result or a transientLapSim result's res.transient (a whole transientLapSim result is accepted:
%        its .transient is used)
%   res.t           n x 1 time [s]
%   res.zu          4 x n (or n x 4) unsprung heave [m], FL FR RL RR (maneuverSim / transientLapSim log it; zeros on the
%                   28-state model). Fallback: res.x, n x nStates states (nStates x n accepted), names from
%                   transientStateNames() or res.stateNames (cellstr override), 'zu_FL' 'zu_FR' 'zu_RL' 'zu_RR' [m]
%   res.Fz          4 x n (or n x 4) tyre load [N] (res.out.Fz preferred when present)
%   res.FzLink      (optional) 4 x n force the suspension puts on each wheel = on the chassis [N]: its peak per corner
%                   goes in the subtitle (the frame's kerb-strike load, structure/kerbStrikeLoads.m)
%   res.M.unsprungDof (optional) 0 = the rigid-unsprung 28-state model: zu is ignored
%   H.ax, H.fz (4 lines), H.zu (4 lines, empty when rigid), H.lift (lift-off markers), H.minFz_N (1 x 4),
%   H.unloadedPct (1 x 4, % of time with Fz <= 0), H.zuRange_mm (1 x 4 peak-to-peak), H.peakFzLink_N (1 x 4),
%   H.rigid, H.note
%
% Teaching note: grip only exists while Fz > 0, and the tyre's grip per newton falls with load variation (load
% sensitivity), so a corner that oscillates at the wheel-hop frequency loses mean grip even when it never leaves
% the ground. A large zu swing with deep Fz troughs points at damping (the high-speed damper circuit) or unsprung
% mass (see vizUnsprung); a trough without zu motion points at the body (roll / pitch load transfer) instead.
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
H = struct('ax', ax, 'fz', gobjects(0), 'zu', gobjects(0), 'lift', [], 'minFz_N', nan(1, 4), 'unloadedPct', nan(1, 4), ...
    'zuRange_mm', nan(1, 4), 'peakFzLink_N', nan(1, 4), 'rigid', true, 'note', '');
if nargin >= 2 && isstruct(res) && isfield(res, 'transient') && isstruct(res.transient), res = res.transient; end   % a whole lap result
if nargin < 2 || ~isstruct(res) || ~isfield(res, 't') || isempty(res.t)
    H.note = 'no transient result (res.t)'; noData(ax, H.note, c); return
end
t = res.t(:); n = numel(t);
Fz = [];
if isfield(res, 'out') && isstruct(res.out) && isfield(res.out, 'Fz'), Fz = res.out.Fz;
elseif isfield(res, 'Fz'), Fz = res.Fz; end
Fz = orient(Fz, n, 4);
% unsprung heave: res.zu (logged), else the states
zu = []; notes = {};
rigidModel = isfield(res, 'M') && isstruct(res.M) && isfield(res.M, 'unsprungDof') && ~isempty(res.M.unsprungDof) && res.M.unsprungDof(1) < 0.5;
if isfield(res, 'zu') && ~isempty(res.zu), zu = orient(res.zu, n, 4); end
if isempty(zu) && isfield(res, 'x') && ~isempty(res.x)
    if isfield(res, 'stateNames') && ~isempty(res.stateNames), nm = cellstr(res.stateNames); else, nm = transientStateNames(); end
    x = orient(res.x, n, numel(nm));
    if isempty(x), notes{end + 1} = sprintf('res.x is not n x %d (state names): states ignored', numel(nm));
    else
        [tf, j] = ismember({'zu_FL', 'zu_FR', 'zu_RL', 'zu_RR'}, nm);
        if all(tf), zu = x(:, j); end
    end
end
% the 28-state model logs zu as zeros (and NaN where a step had no zu): no heave motion = rigid unsprung masses
if rigidModel || isempty(zu) || ~any(isfinite(zu(:))) || all(abs(zu(isfinite(zu))) < 1e-12), zu = []; end
H.rigid = isempty(zu);
FzL = [];
if isfield(res, 'FzLink') && ~isempty(res.FzLink), FzL = orient(res.FzLink, n, 4); end
if ~isempty(FzL) && any(isfinite(FzL(:))), H.peakFzLink_N = max(FzL, [], 1, 'omitnan'); end
if isempty(Fz) && H.rigid
    H.note = 'no tyre loads (res.Fz) and no unsprung states'; noData(ax, H.note, c); return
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
    notes{end + 1} = 'no tyre loads (res.Fz)';
end
if ~H.rigid
    yyaxis(ax, 'right');
    for k = 1:4
        H.zu(k) = plot(ax, t, 1000 * zu(:, k), ':', 'Color', col(k, :), 'LineWidth', 1.2, 'Marker', 'none', 'DisplayName', sprintf('zu %s', cn{k}));
    end
    ylabel(ax, 'unsprung heave zu [mm]'); ax.YColor = c.rear;
    H.zuRange_mm = 1000 * (max(zu, [], 1, 'omitnan') - min(zu, [], 1, 'omitnan'));
    yyaxis(ax, 'left');
else
    notes{end + 1} = 'rigid unsprung model (car.transient.unsprungDof off): tyre load only';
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
if any(isfinite(H.peakFzLink_N)), sub = strtrim(sprintf('%s   peak FzLink (chassis) %s N', sub, strjoin(compose('%.0f', H.peakFzLink_N'), ' / '))); end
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
