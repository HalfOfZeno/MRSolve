function V = bfeTriangulation(F, viewName, plane)
%BFETRIANGULATION FS T 1.1.11 node-to-node triangulation test for one rule view, as a pin-jointed planar truss.
%   V = bfeTriangulation(F, 'FBHS')        side view (XZ) of M.views.FBHS, left side
%   V = bfeTriangulation(F, name, 'XZ'|'XY'|'YZ')
%   V.mechanisms  number of independent mechanisms (0 = triangulated: any in-plane load at any node is carried by
%                 member tension / compression alone, which is the T 1.1.11 definition)
%   V.nodes, V.members  after merging collinear mid-nodes; V.free  nodes that move in a mechanism
% Method: project the view's structural members (T 3.2.5: wall >= 1.2 mm and I >= 6695 mm^4; thinner tubes are ignored
% for rule compliance) onto the plane. A node with exactly two collinear members is a point on one straight tube, not a
% node of the view, so it is merged. Then the truss equilibrium matrix B (2n x m) has rank 2n - 3 when there are no
% mechanisms: mechanisms = 2n - 3 - rank(B). This counts infinitesimal mechanisms too (e.g. a loaded point on a
% straight run), which is the case that sends pickup loads into bending.
if nargin < 3, plane = 'XZ'; end
ax = struct('XZ', [1 3], 'XY', [1 2], 'YZ', [2 3]); ax = ax.(plane);
set = F.M.views.(viewName);
inSet = cellfun(@(l) all(ismember(strsplit(l, '-'), set)), F.lab) & F.structural;
E = F.E(inSet, :); lab = F.lab(inSet);
P = F.X(:, ax);
changed = true;
while changed                                                         % merge collinear mid-nodes
    changed = false;
    for n = unique(E(:))'
        r = find(any(E == n, 2));
        if numel(r) ~= 2, continue, end
        o = [E(r(1), E(r(1), :) ~= n), E(r(2), E(r(2), :) ~= n)];
        u1 = P(o(1), :) - P(n, :); u2 = P(o(2), :) - P(n, :);
        if abs(u1(1) * u2(2) - u1(2) * u2(1)) / (norm(u1) * norm(u2)) < sind(0.5) && dot(u1, u2) < 0
            E(r, :) = []; lab(r) = []; E(end+1, :) = o; lab{end+1} = [F.names{o(1)} '-' F.names{o(2)}]; %#ok<AGROW>
            changed = true; break
        end
    end
end
nodes = unique(E(:))'; n = numel(nodes); m = size(E, 1); B = zeros(2 * n, m);
for k = 1:m
    a = find(nodes == E(k, 1)); b = find(nodes == E(k, 2)); d = P(E(k, 2), :) - P(E(k, 1), :); d = d / norm(d);
    B(2*a-1:2*a, k) = -d'; B(2*b-1:2*b, k) = d';
end
rk = rank(B, 1e-9 * norm(B));
V.mechanisms = max(2 * n - 3 - rk, 0);
V.nodes = F.names(nodes); V.members = lab(:); V.view = viewName; V.plane = plane;
% which nodes move in a mechanism: the null space of B' minus the 3 rigid-body motions of the plane
Z = null(B', 1e-9 * norm(B)); Rb = zeros(2 * n, 3);
for a = 1:n, p = P(nodes(a), :); Rb(2*a-1:2*a, :) = [1 0 -p(2); 0 1 p(1)]; end
Rb = orth(Rb); Zm = Z - Rb * (Rb' * Z); mv = vecnorm(reshape(sum(abs(Zm), 2), 2, []), 2, 1);
V.free = V.nodes(mv > 1e-6 * max([mv 1]));
end
