function M = bfeSetTube(M, L)
%BFESETTUBE Override member tubes: L = {a, b, tube; ...} (rows of M.members, either order).
for k = 1:size(L, 1)
    q = (strcmp(M.members.a, L{k, 1}) & strcmp(M.members.b, L{k, 2})) | (strcmp(M.members.a, L{k, 2}) & strcmp(M.members.b, L{k, 1}));
    if nnz(q) ~= 1, error('bfeSetTube:row', '%s-%s: %d rows', L{k, 1}, L{k, 2}, nnz(q)); end
    M.members.tube(q) = L(k, 3);
end
end
