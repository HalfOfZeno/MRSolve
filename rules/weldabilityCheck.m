function W = weldabilityCheck(S, opts)
%WELDABILITYCHECK Fabrication flags for the tube-frame nodes (3 Nov 2026). REPORT ONLY - never a constraint (user).
% Runs on the SimSuite frame topology (structure/frameTorsionFE.m = the MR002E macro topology on the MR003 stations);
% the CAD wireframe must be re-checked the same way once it exists.
%   W = weldabilityCheck(S)                   S = chassis/frameStations output
%   W = weldabilityCheck(S, struct('tabs', P)) P: N x 3 tab feet (car frame, +Y side) -> tab-near-node flags
% Guidelines (flagged when breached):
%   included angle between two welded tubes >= 30 deg  - AWS D1.1 tubular connections (prequalified details start at
%       30 deg) / CIDECT joint guides (theta >= 30 deg): below it the cope "feathers" and the root cannot be reached
%   tubes welded at one node <= 5                      - heat input / distortion / torch access (fabrication practice)
%   bend centreline radius >= 3 x OD                   - FSAE F.5.2.1, FS T 3.8.2
%   tab weld >= 1 OD from a node with >= 3 welded tubes - HAZ overlap and torch access (fabrication practice)
% A hoop / rail / post passing THROUGH a node is one continuous tube (its two segments are not a weld joint).
if nargin < 2, opts = struct(); end
T = frameTorsionFE(S); X = T.X; E = T.E; lab = T.lab; D = T.D; nN = size(X, 1);
names = regexp(lab, '-', 'split'); a = cellfun(@(c) c{1}, names, 'UniformOutput', false); b = cellfun(@(c) c{2}, names, 'UniformOutput', false);
nodeName = cell(nN, 1); for e = 1:size(E, 1), nodeName{E(e, 1)} = a{e}; nodeName{E(e, 2)} = b{e}; end
chains = {{'F1','F7','F8','FUp','FB','FT'}, {'M1','M7','M8','M3','MB','MT'}, {'PB','PM','PT'}, {'F1','FL1','FL2','M1'}, {'BB','PL','F1'}, {'BT','PU','FUp'}};
base = @(s) regexprep(s, '_R$', '');                % mirrored (-Y) node names end in _R
sameTube = @(n, m1, m2) any(cellfun(@(c) isThrough(c, base(n), base(m1), base(m2)), chains));   % n interior to a chain, m1 / m2 its neighbours
rows = cell(0, 5);
for n = 1:nN
    inc = find(E(:, 1) == n | E(:, 2) == n); if numel(inc) < 2, continue, end
    other = arrayfun(@(e) ternary(E(e, 1) == n, E(e, 2), E(e, 1)), inc);
    u = (X(other, :) - X(n, :)); u = u ./ vecnorm(u, 2, 2);
    nThrough = 0; minAng = inf; worst = ''; coin = {};
    for i = 1:numel(inc)
        for j = i + 1:numel(inc)
            if sameTube(nodeName{n}, nodeName{other(i)}, nodeName{other(j)}), nThrough = nThrough + 1; continue, end
            ang = acosd(max(min(dot(u(i, :), u(j, :)), 1), -1));
            if ang < 1, coin{end+1} = sprintf('%s / %s', nodeName{other(i)}, nodeName{other(j)}); continue, end %#ok<AGROW>   % coincident members: topology artefact
            if ang < minAng, minAng = ang; worst = sprintf('%s / %s', nodeName{other(i)}, nodeName{other(j)}); end
        end
    end
    nWeld = numel(inc) - nThrough;
    if ~isempty(coin), rows(end+1, :) = {nodeName{n}, 'coincident (collinear) members in the SimSuite topology', 0, 1, sprintf('%s: one tube in the CAD, not two', strjoin(unique(coin), ', '))}; end %#ok<AGROW>
    if minAng < 30, rows(end+1, :) = {nodeName{n}, 'included angle < 30 deg', minAng, 30, sprintf('tubes to %s: lengthen / re-route one tube or add a gusset', worst)}; end %#ok<AGROW>
    if nWeld > 5, rows(end+1, :) = {nodeName{n}, 'more than 5 tubes welded at the node', nWeld, 5, 'split the node (stagger by ~1 OD) or merge members'}; end %#ok<AGROW>
end
for h = {'fh', 'mh'}
    rr = S.(h{1}).r; od = 25.4;
    if rr < 3 * od, rows(end+1, :) = {upper(h{1}), 'bend radius < 3 x OD', rr, 3 * od, 'F.5.2.1 / FS T 3.8.2'}; end %#ok<AGROW>
end
P = getfield_or(opts, 'tabs', []);
if ~isempty(P)
    crowd = false(nN, 1);
    for n = 1:nN, inc = find(E(:, 1) == n | E(:, 2) == n); crowd(n) = numel(inc) >= 3; end
    tn = getfield_or(opts, 'tabNames', compose('tab%d', (1:size(P, 1))'));
    for k = 1:size(P, 1)
        d = vecnorm(X(crowd & X(:, 2) > 0, :) - P(k, :), 2, 2); cn = nodeName(crowd & X(:, 2) > 0);
        [dm, im] = min(d);
        if dm < 25.4, rows(end+1, :) = {cn{im}, sprintf('%s tab foot %.0f mm from a node with >= 3 tubes', tn{k}, dm), dm, 25.4, 'move the tab ~1 OD along the tube inside its box, or plan the weld order / access'}; end %#ok<AGROW>
    end
end
W = cell2table(rows, 'VariableNames', {'node', 'issue', 'value', 'guideline', 'action'});
end

function v = ternary(c, a, b), if c, v = a; else, v = b; end, end

function t = isThrough(c, n, m1, m2)
i = find(strcmp(c, n)); t = false;
if isempty(i) || i == 1 || i == numel(c), return, end
nb = c([i - 1, i + 1]); t = all(ismember({m1, m2}, nb)) && ~strcmp(m1, m2);
end
