function F = bfeBuild(M)
%BFEBUILD Expand a bfeModel* description into the full (both sides) frame and check that it is a buildable frame.
%   F = bfeBuild(M)
%   F.names{n}, F.X (n x 3 mm), F.id.(name) -> node index ('_' names are the -Y mirrors)
%   F.E (m x 2 node indices), F.lab{m}, F.cls{m}, F.tube{m}, F.D/t/A/I/J (m x 1), F.L, F.structural (T 3.2.5)
%   F.warn  cell of findings: duplicate members, members that pass THROUGH a node without connecting, collinear
%           overlaps and crossings without a node. Each of these makes the FE describe a frame you cannot weld.
% Teaching note: the FE is only as true as its topology. The 16 Nov frameTorsionFE carried F1-M1 and F1-FL1-FL2-M1
% (the same line, twice): this check exists so that can't happen silently again.
nd = M.nodes; names = {}; X = zeros(0, 3);
for k = 1:height(nd)
    names{end+1} = nd.name{k}; X(end+1, :) = [nd.x(k) nd.y(k) nd.z(k)]; %#ok<AGROW>
    if ~nd.centre(k), names{end+1} = [nd.name{k} '_']; X(end+1, :) = [nd.x(k) -nd.y(k) nd.z(k)]; end %#ok<AGROW>
end
id = struct(); for k = 1:numel(names), id.(names{k}) = k; end
centre = nd.name(nd.centre);
mirName = @(s) mirrorName(s, centre);
E = zeros(0, 2); lab = {}; cls = {}; tube = {};
for k = 1:height(M.members)
    a = M.members.a{k}; b = M.members.b{k};
    pairs = {a, b};
    if M.members.mirror{k} == 'y', pairs(end+1, :) = {mirName(a), mirName(b)}; end %#ok<AGROW>
    for j = 1:size(pairs, 1)
        if ~isfield(id, pairs{j,1}) || ~isfield(id, pairs{j,2}), error('bfeBuild:node', 'Unknown node in %s-%s', pairs{j,1}, pairs{j,2}); end
        E(end+1, :) = [id.(pairs{j,1}) id.(pairs{j,2})]; lab{end+1} = [pairs{j,1} '-' pairs{j,2}]; %#ok<AGROW>
        cls{end+1} = M.members.cls{k}; tube{end+1} = M.members.tube{k}; %#ok<AGROW>
    end
end
% drop nodes no member uses (e.g. a centre node whose X-brace was deleted): a free node would make K singular
used = unique(E(:)); keep = false(numel(names), 1); keep(used) = true; newId = cumsum(keep);
names = names(keep); X = X(keep, :); E = newId(E); if size(E, 2) == 1, E = E'; end
id = struct(); for k = 1:numel(names), id.(names{k}) = k; end
m = size(E, 1);
D = zeros(m, 1); t = D; for e = 1:m, p = M.tubes.(tube{e}); D(e) = p(1); t(e) = p(2); end
d = D - 2 * t; A = pi / 4 * (D.^2 - d.^2); I = pi / 64 * (D.^4 - d.^4); J = 2 * I;
L = vecnorm(X(E(:, 2), :) - X(E(:, 1), :), 2, 2);
F = struct('names', {names}, 'X', X, 'id', id, 'E', E, 'lab', {lab(:)}, 'cls', {cls(:)}, 'tube', {tube(:)}, ...
    'D', D, 't', t, 'A', A, 'I', I, 'J', J, 'L', L, 'structural', t >= 1.2 & I >= 6695, 'M', M);
% ---- buildability checks ---------------------------------------------------------------------------------------------
w = {}; tol = 0.5;                                                     % mm
if any(L < 1), w{end+1} = 'zero-length member'; end
key = sort(E, 2); [~, ia] = unique(key, 'rows'); dup = setdiff(1:m, ia);
for e = dup, w{end+1} = sprintf('duplicate member %s', lab{e}); end %#ok<AGROW>
for e = 1:m                                                            % a node lying inside a member
    a = X(E(e,1), :); b = X(E(e,2), :); u = (b - a) / L(e);
    for n = setdiff(1:size(X, 1), E(e, :))
        s = dot(X(n, :) - a, u);
        if s > tol && s < L(e) - tol && norm(X(n, :) - a - s * u) < tol
            w{end+1} = sprintf('%s passes through node %s without connecting (split it or delete it)', lab{e}, names{n}); %#ok<AGROW>
        end
    end
end
for e = 1:m, for f = e+1:m                                             % crossings without a node
    if any(ismember(E(e, :), E(f, :))), continue, end
    [dmin, s1, s2] = segDist(X(E(e,1),:), X(E(e,2),:), X(E(f,1),:), X(E(f,2),:));
    if dmin < 0.5 * (D(e) + D(f)) && s1 > 0.02 && s1 < 0.98 && s2 > 0.02 && s2 < 0.98
        w{end+1} = sprintf('%s and %s cross (%.0f mm apart) without a node', lab{e}, lab{f}, dmin); %#ok<AGROW>
    end
end, end
F.warn = w(:);
end

function s = mirrorName(s, centre)
if any(strcmp(s, centre)), return, end
if endsWith(s, '_'), s = s(1:end-1); else, s = [s '_']; end
end

function [d, s, t] = segDist(p1, q1, p2, q2)
% closest distance between segments p1-q1 and p2-q2 (parameters s, t in 0..1)
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2; a = dot(d1, d1); e = dot(d2, d2); f = dot(d2, r); c = dot(d1, r); b = dot(d1, d2);
den = a * e - b^2;
if den > 1e-9, s = min(max((b * f - c * e) / den, 0), 1); else, s = 0; end
t = (b * s + f) / e;
if t < 0, t = 0; s = min(max(-c / a, 0), 1); elseif t > 1, t = 1; s = min(max((b - c) / a, 0), 1); end
d = norm(p1 + s * d1 - (p2 + t * d2));
end
