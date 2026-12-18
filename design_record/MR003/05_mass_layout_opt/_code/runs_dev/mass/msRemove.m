function M = msRemove(M, pairs, mode)
%MSREMOVE Mass study: remove member rows of a bfe model by node names (either order).
%   M = msRemove(M, {a, b; ...})            remove the rows (a mirrored row goes with both sides)
%   M = msRemove(M, {a, b; ...}, 'keepL')   keep only the side as written in the row (mirror 'y' -> 'n')
%   M = msRemove(M, {a, b; ...}, 'keepR')   keep only the mirrored side (row renamed to its mirror, mirror 'n')
if nargin < 3, mode = 'all'; end
cen = M.centreNames;
for k = 1:size(pairs, 1)
    q = (strcmp(M.members.a, pairs{k, 1}) & strcmp(M.members.b, pairs{k, 2})) | (strcmp(M.members.a, pairs{k, 2}) & strcmp(M.members.b, pairs{k, 1}));
    if nnz(q) ~= 1, error('msRemove:row', '%s-%s: %d rows', pairs{k, 1}, pairs{k, 2}, nnz(q)); end
    switch mode
        case 'all', M.members(q, :) = [];
        case 'keepL', if ~strcmp(M.members.mirror{q}, 'y'), error('msRemove:mirror', '%s-%s is not mirrored', pairs{k, 1}, pairs{k, 2}); end
            M.members.mirror(q) = {'n'};
        case 'keepR', if ~strcmp(M.members.mirror{q}, 'y'), error('msRemove:mirror', '%s-%s is not mirrored', pairs{k, 1}, pairs{k, 2}); end
            M.members.a(q) = {fl(M.members.a{q}, cen)}; M.members.b(q) = {fl(M.members.b{q}, cen)}; M.members.mirror(q) = {'n'};
    end
end
end
function s = fl(s, cen)
if any(strcmp(cen, s)), return, end
if endsWith(s, '_'), s = s(1:end - 1); else, s = [s '_']; end
end
