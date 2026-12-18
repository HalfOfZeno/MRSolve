function M = bfeSplit(M, a, b, name, xyz)
%BFESPLIT Split member a-b of a bfeModel at a new node (18 Nov 2026, SHADOW frame2): the node lies on the member, the two
% halves keep its class / tube / mirror flag. xyz = left-side coordinates. Used for brackets that land on a hoop leg.
r = find((strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a)), 1);
if isempty(r), error('bfeSplit:member', 'no member %s-%s', a, b); end
r1 = M.members(r, :); r2 = r1; r1.b = {name}; r2.a = {name};
M.members = [M.members(1:r - 1, :); r1; r2; M.members(r + 1:end, :)];
n = M.nodes(1, :); n.name = {name}; n.x = xyz(1); n.y = xyz(2); n.z = xyz(3); n.centre = false;
if ~isempty(M.nodes.Properties.RowNames), n.Properties.RowNames = {name}; end
M.nodes = [M.nodes; n]; M.allNodes.(name) = xyz(:)';
v = fieldnames(M.views); for k = 1:numel(v), L = M.views.(v{k}); if any(strcmp(L, a)) && any(strcmp(L, b)), M.views.(v{k}) = [L, {name}]; end, end
end
