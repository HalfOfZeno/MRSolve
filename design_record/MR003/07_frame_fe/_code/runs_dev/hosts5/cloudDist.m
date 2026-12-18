function d = cloudDist(name, P, Q)
%CLOUDDIST Nearest distance from each row of Q to the point cloud P (17 Nov 2026, shadow). The KD-tree of each cloud is
% built once per MATLAB process and cached by name, size and checksum (the keep-out clouds are fixed during a solve).
persistent M
if isempty(M), M = containers.Map(); end
key = sprintf('%s_%d_%.6g', name, size(P, 1), sum(P(:)));
if ~isKey(M, key), M(key) = KDTreeSearcher(P); end
[~, d] = knnsearch(M(key), Q);
end
