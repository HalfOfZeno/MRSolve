function H = vizUnsprung(ax, U)
%VIZUNSPRUNG Unsprung mass per corner as stacked bars by component (MR004 dashboards, 4 Nov 2026), each corner
% annotated with its total, wheel spin inertia and unsprung CG height, the total in the title and the count of
% not-measured components in the subtitle.
%
%   H = vizUnsprung(ax, U)
%   ax   axes ([] = a new figure)
%   U.corner   1 x 4 struct array (FL FR RL RR; .name overrides the label) with
%              .components  table: name, mass_kg, r_mm (radius from the wheel axis), source (free text; a source
%                           containing PLACEHOLDER, ESTIMATE or REPLACE counts as not measured - mass/unsprungModel.m
%                           tags its rows ESTIMATE / REPLACE)
%              .mass_kg (corner total), .wheelInertia_kgm2 (spin inertia), .cgHeight_m
%   U.total_kg (optional; else the sum of the corners)
%   H.ax, H.bars (one bar series per component), H.labels, H.mass (4 x nComp, kg), H.components (names, bar order),
%   H.corner_kg (1 x 4), H.total_kg, H.note
%
% Teaching note: the unsprung mass m_u rides on the tyre spring alone, so the wheel-hop mode sits at
% f = sqrt((k_wheel + k_tyre) / m_u) / 2 pi; a lighter corner moves that mode up and away from the body modes and
% needs less damper force to keep the contact patch loaded over bumps (Smith, Tune to Win; Guiggiani, ride and road
% holding). Mass far from the wheel axis (rim, tyre, rotor ring) also costs twice in acceleration and braking: each
% wheel adds I_w / r^2 to the effective mass the engine and brakes must accelerate.
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
H = struct('ax', ax, 'bars', [], 'labels', gobjects(0), 'mass', [], 'components', strings(0, 1), 'corner_kg', nan(1, 4), 'total_kg', NaN, 'note', '');
if nargin < 2 || ~isstruct(U) || ~isfield(U, 'corner') || isempty(U.corner)
    H.note = 'no unsprung model (U.corner)'; noData(ax, H.note, c); return
end
C = U.corner(:)'; nC = numel(C);
cn = {'FL', 'FR', 'RL', 'RR'}; if nC ~= 4, cn = compose('corner %d', 1:nC); end
for k = 1:nC, if isfield(C, 'name') && ~isempty(C(k).name), cn{k} = char(C(k).name); end, end
% union of the component names (first-seen order)
names = strings(0, 1);
for k = 1:nC
    if isfield(C, 'components') && istable(C(k).components) && ismember('name', C(k).components.Properties.VariableNames)
        names = [names; string(C(k).components.name(:))]; %#ok<AGROW>
    end
end
names = unique(names, 'stable'); nN = numel(names);
M = zeros(nC, nN); nPh = 0; nRows = 0;
for k = 1:nC
    if ~isfield(C, 'components') || ~istable(C(k).components) || ~all(ismember({'name', 'mass_kg'}, C(k).components.Properties.VariableNames)), continue, end
    T = C(k).components; [~, j] = ismember(string(T.name), names);
    for q = 1:height(T), M(k, j(q)) = M(k, j(q)) + double(T.mass_kg(q)); end
    nRows = nRows + height(T);
    if ismember('source', T.Properties.VariableNames), nPh = nPh + nnz(contains(string(T.source), ["PLACEHOLDER", "ESTIMATE", "REPLACE"], 'IgnoreCase', true)); end
end
tot = sum(M, 2)';
for k = 1:nC, if isfield(C, 'mass_kg') && ~isempty(C(k).mass_kg) && isfinite(C(k).mass_kg), tot(k) = C(k).mass_kg; end, end
if nN == 0 && all(~isfinite(tot) | tot == 0)
    H.note = 'no unsprung components'; noData(ax, H.note, c); return
end
notes = {};
mis = abs(tot - sum(M, 2)') > 0.01 & nN > 0;
if any(mis), notes{end + 1} = sprintf('corner mass_kg differs from the component sum at %s', strjoin(cn(mis), ', ')); end
X = categorical(cn, cn);
if nN > 0
    H.bars = bar(ax, X, M, 0.55, 'stacked', 'EdgeColor', 'none');
    nS = size(c.series, 1);
    for q = 1:nN
        H.bars(q).FaceColor = c.series(mod(q - 1, nS) + 1, :) * (1 - 0.35 * floor((q - 1) / nS));
        H.bars(q).DisplayName = char(names(q));
    end
else
    H.bars = bar(ax, X, tot, 0.55, 'FaceColor', c.neutral, 'DisplayName', 'corner total (no component table)');
end
for k = 1:nC
    s = sprintf('%.2f kg', tot(k));
    if isfield(C, 'wheelInertia_kgm2') && ~isempty(C(k).wheelInertia_kgm2) && isfinite(C(k).wheelInertia_kgm2), s = sprintf('%s\nI_w %.3f kg m^2', s, C(k).wheelInertia_kgm2); end
    if isfield(C, 'cgHeight_m') && ~isempty(C(k).cgHeight_m) && isfinite(C(k).cgHeight_m), s = sprintf('%s\nCG %.0f mm', s, 1000 * C(k).cgHeight_m); end
    H.labels(end + 1) = text(ax, k, max(tot(k), sum(M(k, :))), s, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8, 'Interpreter', 'none');
end
ylim(ax, [0, 1.35 * max([tot, sum(M, 2)', 1])]);
ylabel(ax, 'unsprung mass [kg]');
H.mass = M; H.components = names; H.corner_kg = tot;
H.total_kg = sum(tot); if isfield(U, 'total_kg') && ~isempty(U.total_kg) && isfinite(U.total_kg), H.total_kg = U.total_kg; end
ttl = sprintf('Unsprung mass: %.1f kg total', H.total_kg);
if nC == 4, ttl = sprintf('%s (front %.2f / rear %.2f kg per corner)', ttl, mean(tot(1:2)), mean(tot(3:4))); end
title(ax, ttl, 'FontWeight', 'normal');
sub = sprintf('%d of %d component rows not measured (PLACEHOLDER / ESTIMATE / REPLACE)', nPh, nRows);
if ~isempty(notes), sub = [sub '   (' strjoin(notes, '; ') ')']; end
subtitle(ax, sub, 'FontSize', 8, 'Color', c.neutral, 'Interpreter', 'none');
legend(ax, 'Location', 'eastoutside', 'Interpreter', 'none');
H.note = strjoin(notes, '; ');
end

function noData(ax, msg, c)
text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral, 'Interpreter', 'none');
set(ax, 'XTick', [], 'YTick', []);
end
