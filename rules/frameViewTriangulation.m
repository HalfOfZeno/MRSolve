function [ok, info] = frameViewTriangulation(FM, active, opts)
%FRAMEVIEWTRIANGULATION FS T 1.1.11 node-to-node triangulation of a frame region, tested in a projected plane
% (4 Nov 2026, MR005-F). Default use: FS T 3.11.5 - the lower end of each Main Hoop brace (PT) must be supported back to
% the upper (M8) and lower (M1) attachment points of the Main Hoop to the side impact structure by a node-to-node
% triangulated structure. T 3.11.5 does not name the plane; side view (XZ) is the natural reading (FS query recommended).
%
%   [ok, info] = frameViewTriangulation(FM, active)          FM: structure/frameMacroModel, active: element mask (default all)
%   opts.plane   'XZ' (default) | 'XY' | 'YZ'
%   opts.roles   member roles that may provide the support (default {'support'}: T 3.2.1 class C rule tubes; Non Structural
%                tubing, the hoops, the MH braces and the engine never count)
%   opts.pins    station names pinned (default {'M1', 'M8'});  opts.check  station names that must be rigid (default {'PT'})
%
% Method: the projected members form a planar pin-jointed truss. A node is triangulated when it cannot move with the pins
% held, i.e. it has no component in the null space of the reduced truss stiffness matrix (Maxwell: a rigid planar truss of
% n nodes needs 2n - 3 independent bars). Mid-span split nodes on a straight bar have their own local null mode, which
% does not involve the checked node, so collinear splits do not trip the test. Left side only (Y > -1 mm): the right side
% is the mirror.
if nargin < 2 || isempty(active), active = true(size(FM.E, 1), 1); end
if nargin < 3, opts = struct(); end
plane = getfield_or(opts, 'plane', 'XZ'); ax = struct('XZ', [1 3], 'XY', [1 2], 'YZ', [2 3]); p = ax.(plane);
roles = getfield_or(opts, 'roles', {'support'}); pinsN = getfield_or(opts, 'pins', {'M1', 'M8'}); chk = getfield_or(opts, 'check', {'PT'});
X = FM.X; role = FM.members.role(FM.elMember);
use = active(:) & ismember(role, roles) & all(reshape(X(FM.E, 2), [], 2) > -1, 2);
% one bar per MEMBER between its two end nodes (T 1.1.11 node-to-node: a member meeting another mid-span does not
% triangulate, and crossing splits would otherwise add near-collinear chains that are numerical near-mechanisms)
Ee = FM.E(use, :); emU = FM.elMember(use); um = unique(emU); E = zeros(0, 2);
for q = 1:numel(um)
    nq = Ee(emU == um(q), :); [v, ~, c] = unique(nq(:)); deg = accumarray(c, 1); ends = v(deg == 1);
    if numel(ends) == 2, E(end + 1, :) = ends(:)'; end %#ok<AGROW>
end
d = X(E(:, 2), p) - X(E(:, 1), p); Lp = vecnorm(d, 2, 2); E = E(Lp > 1, :); d = d(Lp > 1, :); Lp = Lp(Lp > 1);
st = FM.stations; nodeOf = @(nm) nearest(X, st.(nm));
pinN = cellfun(nodeOf, pinsN); chkN = cellfun(nodeOf, chk);
nodes = unique([E(:); pinN(:); chkN(:)]); n = numel(nodes); idx = zeros(max(nodes), 1); idx(nodes) = 1:n;
K = zeros(2 * n);
for e = 1:size(E, 1)
    u = d(e, :) / Lp(e); k = (u' * u) / Lp(e); a = 2 * idx(E(e, 1)) + (-1:0); b = 2 * idx(E(e, 2)) + (-1:0);
    K(a, a) = K(a, a) + k; K(b, b) = K(b, b) + k; K(a, b) = K(a, b) - k; K(b, a) = K(b, a) - k;
end
fixed = reshape([2 * idx(pinN)' - 1; 2 * idx(pinN)'], 1, []); free = setdiff(1:2 * n, fixed);
[~, S, V] = svd(K(free, free)); s = diag(S); tol = max(1e-12, 1e-9 * max([s; 1e-12]));
Nn = V(:, s <= tol);                                       % mechanism modes
info = struct('plane', plane, 'nodes', n, 'bars', size(E, 1), 'mechanisms', size(Nn, 2), 'check', {chk}, 'rigid', true(1, numel(chk)));
for q = 1:numel(chkN)
    r = arrayfun(@(dd) find(free == dd), 2 * idx(chkN(q)) + (-1:0), 'UniformOutput', false);
    r = [r{:}];
    info.rigid(q) = isempty(Nn) || isempty(r) || norm(Nn(r, :), 'fro') < 1e-6;
    if isempty(r), info.rigid(q) = true; end   % a checked node that is itself pinned
end
connected = ismember(chkN, E(:));
info.rigid = info.rigid & connected(:)';
ok = all(info.rigid);
end

function j = nearest(X, p)
[~, j] = min(vecnorm(X - p, 2, 2));
end
