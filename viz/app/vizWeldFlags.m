function H = vizWeldFlags(ax, S, W)
%VIZWELDFLAGS The frame in 3-D with the weldability flags of rules/weldabilityCheck.m on its nodes (MR004
% dashboards, 4 Nov 2026): one marker per flagged node, sized by the worst breach of its guidelines, labelled with
% its issues. Report only - the flags are never a constraint.
%
%   H = vizWeldFlags(ax, S)          W = weldabilityCheck(S)
%   H = vizWeldFlags(ax, S, W)
%   ax   axes ([] = a new figure)
%   S    chassis/frameStations output (the frame is structure/frameTorsionFE(S))
%   W    weldabilityCheck(S) table: node, issue, value, guideline, action. Node names follow frameTorsionFE(S).lab
%        ('F1', mirrored '-Y' nodes 'F1_R'); 'FH' / 'MH' (bend-radius rows) are placed at the hoop top.
%   H.ax, H.frame (line), H.markers (one scatter per issue type: filled = angle / bend, ring = tube count / tab),
%   H.labels (nodes within 60 mm share one), H.nodes (table: node, xyz, severity = worst over its issues, issues),
%   H.unmapped (node names not found), H.note
%
% Severity = relative breach |value - guideline| / |guideline| clipped to 0.1..1 (an 8 deg joint against the 30 deg
% guideline is 0.73; 9 tubes against 5 is 0.8). Coincident-member rows are SimSuite topology artefacts (one tube in
% the CAD): small hollow grey markers.
%
% Teaching note: below ~30 deg included angle the cope feathers and the root of the weld cannot be reached (AWS D1.1,
% CIDECT), and a node with more than five tubes concentrates heat input and distortion - so a node flagged on both
% (here typically the lower Front Hoop corner F1) is the first place to stagger the members by ~1 OD or re-route a
% brace; the stiffness cost of moving a node 25 mm is small, the cost of a cracked joint is the car.
if nargin < 1 || isempty(ax) || ~isgraphics(ax), ax = axes(figure('Color', 'w')); end
c = vizColors();
cla(ax, 'reset'); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
H = struct('ax', ax, 'frame', [], 'markers', gobjects(0), 'labels', gobjects(0), 'nodes', table(), 'unmapped', {{}}, 'note', '');
if nargin < 2 || ~isstruct(S) || isempty(fieldnames(S))
    H.note = 'no frame stations (S)'; noData(ax, H.note, c); return
end
try
    T = frameTorsionFE(S);
catch err
    H.note = ['frame: ' err.message]; noData(ax, H.note, c); return
end
X = T.X; E = T.E; nE = size(E, 1);
seg = nan(3 * nE, 3); seg(1:3:end, :) = X(E(:, 1), :); seg(2:3:end, :) = X(E(:, 2), :);
H.frame = plot3(ax, seg(:, 1), seg(:, 2), seg(:, 3), '-', 'Color', c.neutral, 'LineWidth', 1.4, 'DisplayName', sprintf('frame (%d tubes)', nE));
axis(ax, 'equal', 'tight'); view(ax, 3);
lims = [xlim(ax); ylim(ax); zlim(ax)]; d = 0.06 * max(diff(lims, 1, 2));          % a little room around the frame
xlim(ax, lims(1, :) + [-d d]); ylim(ax, lims(2, :) + [-d d]); zlim(ax, lims(3, :) + [-d d]);
xlabel(ax, 'X [mm] rearward'); ylabel(ax, 'Y [mm] left'); zlabel(ax, 'Z [mm] up');
if nargin < 3
    try W = weldabilityCheck(S); catch err, W = []; H.note = ['weldabilityCheck: ' err.message]; end
end
if ~istable(W) || height(W) == 0 || ~all(ismember({'node', 'issue'}, W.Properties.VariableNames))
    if isempty(H.note), H.note = 'no weldability flags'; end
    title(ax, 'Weldability: no flags', 'FontWeight', 'normal');
    text(ax, 0.02, 0.95, H.note, 'Units', 'normalized', 'Color', c.neutral, 'Interpreter', 'none');
    return
end
% ---- node name -> coordinates (the same naming as weldabilityCheck) -----------------------------------------------
nN = size(X, 1); nodeName = repmat({''}, nN, 1);
ab = regexp(T.lab, '-', 'split');
for e = 1:nE, nodeName{E(e, 1)} = ab{e}{1}; nodeName{E(e, 2)} = ab{e}{2}; end
xyzOf = @(nm) nodeXYZ(nm, nodeName, X);
% ---- rows -> nodes ----------------------------------------------------------------------------------------------
wn = string(W.node); wi = string(W.issue);
wv = nan(height(W), 1); wg = nan(height(W), 1);
if ismember('value', W.Properties.VariableNames), wv = double(W.value); end
if ismember('guideline', W.Properties.VariableNames), wg = double(W.guideline); end
coin = contains(wi, 'coincident', 'IgnoreCase', true);
sev = min(max(abs(wv - wg) ./ max(abs(wg), eps), 0.1), 1); sev(~isfinite(sev)) = 0.5; sev(coin) = 0.1;
un = unique(wn, 'stable'); nU = numel(un);
types = ["angle", "count", "bend", "tab", "other"]; tcol = [c.warn; c.rear; c.series(4, :); c.series(5, :); c.front];
tname = ["included angle < 30 deg", "> 5 tubes at the node", "bend radius < 3 OD", "tab near a crowded node", "other"];
filled = [true false true false true];                       % rings for count / tab so they stay visible over a filled marker
P = nan(nU, 3); sv = zeros(nU, 1); iss = strings(nU, 1); onlyCoin = false(nU, 1); svT = zeros(nU, numel(types));
for i = 1:nU
    j = find(wn == un(i)); P(i, :) = xyzOf(char(un(i)));
    sv(i) = max(sev(j)); onlyCoin(i) = all(coin(j));
    si = strings(1, numel(j)); for q = 1:numel(j), si(q) = shortIssue(wi(j(q)), wv(j(q)), wg(j(q))); end
    iss(i) = strjoin(si, '; ');
    for q = j(~coin(j))', k = find(types == issueType(wi(q))); svT(i, k) = max(svT(i, k), sev(q)); end
end
ok = all(isfinite(P), 2);
H.unmapped = cellstr(un(~ok))';
H.nodes = table(un(ok), P(ok, :), sv(ok), iss(ok), 'VariableNames', {'node', 'xyz', 'severity', 'issues'});
% ---- markers: one scatter per issue type, sized by that type's worst breach at the node ---------------------------
for k = 1:numel(types)
    m = ok & svT(:, k) > 0;
    if ~any(m), continue, end
    sz = 40 + 420 * svT(m, k); nm = sprintf('%s (%d nodes)', tname(k), nnz(m));
    if filled(k)
        H.markers(end + 1) = scatter3(ax, P(m, 1), P(m, 2), P(m, 3), sz, tcol(k, :), 'filled', 'MarkerFaceAlpha', 0.7, ...
            'MarkerEdgeColor', tcol(k, :) * 0.6, 'DisplayName', nm);
    else
        H.markers(end + 1) = scatter3(ax, P(m, 1), P(m, 2), P(m, 3), 1.8 * sz, tcol(k, :), 'LineWidth', 2, 'DisplayName', nm);
    end
end
m = ok & onlyCoin;
if any(m)
    H.markers(end + 1) = scatter3(ax, P(m, 1), P(m, 2), P(m, 3), 40 + 420 * sv(m), c.neutral, 'LineWidth', 1.2, ...
        'DisplayName', sprintf('coincident members, topology artefact (%d)', nnz(m)));
end
% ---- labels: a mirrored pair with the same issues is labelled once; nodes within 60 mm share one label ------------
done = false(nU, 1); anchor = zeros(0, 3); txt = strings(0, 1);
for i = find(ok)'
    if done(i), continue, end
    lab = string(sprintf('%s: %s', un(i), iss(i)));
    base = regexprep(un(i), '_R$', ''); pair = find(un == base | un == base + "_R"); pair = pair(pair ~= i);
    shared = ~isempty(pair) && iss(pair(1)) == iss(i) && ok(pair(1));
    li = i; done(i) = true;
    if shared
        lab = string(sprintf('%s (both sides): %s', base, iss(i))); done(pair(1)) = true;
        if P(pair(1), 2) > P(i, 2), li = pair(1); end                      % a shared label sits on the +Y node
    end
    a = find(vecnorm(anchor - P(li, :), 2, 2) < 60, 1);
    if isempty(a), anchor(end + 1, :) = P(li, :); txt(end + 1, 1) = lab; else, txt(a) = txt(a) + newline + lab; end %#ok<AGROW>
end
for a = 1:numel(txt)
    H.labels(end + 1) = text(ax, anchor(a, 1), anchor(a, 2), anchor(a, 3) + 25, char(txt(a)), 'FontSize', 7, 'Interpreter', 'none', ...
        'VerticalAlignment', 'bottom');
end
legend(ax, 'Location', 'northeastoutside', 'Interpreter', 'none');
nReal = nnz(~coin);
title(ax, sprintf('Weldability flags: %d issues at %d nodes (+%d topology artefacts); report only, never a constraint', ...
    nReal, nnz(ok & ~onlyCoin), nnz(coin)), 'FontWeight', 'normal', 'Interpreter', 'none');
sub = 'marker area ~ worst relative breach of the guideline (AWS D1.1 / CIDECT angle, 5-tube node, F.5.2.1 bend radius)';
if ~isempty(H.unmapped), sub = sprintf('%s   (not placed: %s)', sub, strjoin(H.unmapped, ', ')); H.note = ['unmapped nodes: ' strjoin(H.unmapped, ', ')]; end
subtitle(ax, sub, 'FontSize', 8, 'Color', c.neutral, 'Interpreter', 'none');
end

function p = nodeXYZ(nm, nodeName, X)
% coordinates of a weldabilityCheck node name; 'FH' / 'MH' (hoop bend rows) -> the middle of the hoop top
p = nan(1, 3);
j = find(strcmp(nodeName, nm), 1);
if ~isempty(j), p = X(j, :); return, end
alias = struct('FH', 'FT', 'MH', 'MT');
if isfield(alias, nm)
    a = find(strcmp(nodeName, alias.(nm)), 1); b = find(strcmp(nodeName, [alias.(nm) '_R']), 1);
    if ~isempty(a) && ~isempty(b), p = (X(a, :) + X(b, :)) / 2; elseif ~isempty(a), p = X(a, :); end
end
end

function t = issueType(s)
s = lower(s);
if contains(s, 'angle'), t = "angle";
elseif contains(s, 'tubes welded') || contains(s, 'more than'), t = "count";
elseif contains(s, 'bend'), t = "bend";
elseif contains(s, 'tab'), t = "tab";
else, t = "other";
end
end

function s = shortIssue(issue, v, g)
switch issueType(issue)
    case "angle", s = sprintf("angle %.0f < %.0f deg", v, g);
    case "count", s = sprintf("%d tubes > %d", round(v), round(g));
    case "bend", s = sprintf("bend R %.0f < %.0f", v, g);
    case "tab", s = sprintf("tab %.0f mm from node", v);
    otherwise
        if contains(lower(issue), 'coincident'), s = "coincident members";
        else, s = string(issue); if strlength(s) > 40, s = extractBefore(s, 40) + "."; end, end
end
end

function noData(ax, msg, c)
text(ax, 0.5, 0.5, msg, 'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', c.neutral, 'Interpreter', 'none');
set(ax, 'XTick', [], 'YTick', []);
end
