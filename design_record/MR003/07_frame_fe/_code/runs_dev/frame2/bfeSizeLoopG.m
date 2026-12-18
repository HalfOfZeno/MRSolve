function [M, Q, hist] = bfeSizeLoopG(I, car, M, LCs, opts)
%BFESIZELOOPG Sizing with gusset credit (17 Nov 2026; SHADOW frame2): members that still fail at the gusset tip go up one size
% per pass (N -> C -> B -> A, mirrored pairs together). hist: pass, ok, gusseted, fail, worst utilG, tube kg, gusset kg.
if nargin < 5, opts = struct(); end
ord = {'N', 'C', 'B', 'A'}; so = struct('cases', LCs); f = fieldnames(opts); for k = 1:numel(f), so.(f{k}) = opts.(f{k}); end
cen = M.centreNames; hist = zeros(0, 7);
for pass = 1:8
    Q = bfeGussetCredit(bfeStrength(M, I.S, car, so)); gt = Q.gtable; eng = strcmp(Q.role, 'engine');
    hist(end + 1, :) = [pass, nnz(strcmp(gt.status, 'ok') & ~eng), Q.nGussetMembers, Q.nFail, max(gt.utilG), Q.massTube, Q.gussetMass]; %#ok<AGROW>
    ov = find(strcmp(gt.status, 'FAIL')); if isempty(ov), break, end
    up = false(height(M.members), 1);
    for e = ov'
        p = strsplit(Q.lab{e}, '-'); a = p{1}; b = p{2};
        r = find((strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a)), 1);
        if isempty(r), a2 = fl(a, cen); b2 = fl(b, cen);
            r = find(strcmp(M.members.mirror, 'y') & ((strcmp(M.members.a, a2) & strcmp(M.members.b, b2)) | (strcmp(M.members.a, b2) & strcmp(M.members.b, a2))), 1); end
        if ~isempty(r), up(r) = true; end
    end
    ch = false;
    for r = find(up)', k = find(strcmp(ord, M.members.tube{r})); if isempty(k) || k == numel(ord), continue, end; M.members.tube{r} = ord{k + 1}; ch = true; end
    if ~ch, break, end
end
end
function s = fl(s, cen)
if any(strcmp(cen, s)), return, end
if endsWith(s, '_'), s = s(1:end - 1); else, s = [s '_']; end
end
