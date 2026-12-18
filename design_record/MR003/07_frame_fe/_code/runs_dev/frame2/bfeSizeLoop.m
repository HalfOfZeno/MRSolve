function [M, Q, hist] = bfeSizeLoop(I, car, o, LCs, opts)
%BFESIZELOOP Fully-stressed sizing of a bfe frame variant (17 Nov 2026, MR003 r4/r5; SHADOW runs/_dev/frame2).
% Every member starts at its rule-class tube (bfeModelR3). Members over the allowable in frame2/bfeStrength (static, the
% suite's load cases, engine as a stiff body) go up one size per pass, N -> C -> B -> A (catalogue S6), mirrored pairs
% together, until every member passes or the over-stressed ones are already at A. hist: pass, n over, worst, tube mass.
if nargin < 5, opts = struct(); end
ord = {'N', 'C', 'B', 'A'}; M = bfeModelR3(I.S, I.hpF, I.hpR, o); hist = zeros(0, 4); so = struct('cases', LCs);
f = fieldnames(opts); for k = 1:numel(f), so.(f{k}) = opts.(f{k}); end
cen = M.centreNames; flip = @(s) flipName(s, cen);
for pass = 1:12
    Q = bfeStrength(M, I.S, car, so); u = max(Q.util, [], 2); u(strcmp(Q.role, 'engine')) = 0;
    hist(end + 1, :) = [pass, nnz(u > 1), max(u), Q.massTube]; %#ok<AGROW>
    ov = find(u > 1); if isempty(ov), break, end
    up = false(height(M.members), 1);
    for e = ov'
        p = strsplit(Q.lab{e}, '-'); a = p{1}; b = p{2};
        r = find((strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a)), 1);
        if isempty(r), a2 = flip(a); b2 = flip(b);
            r = find(strcmp(M.members.mirror, 'y') & ((strcmp(M.members.a, a2) & strcmp(M.members.b, b2)) | (strcmp(M.members.a, b2) & strcmp(M.members.b, a2))), 1); end
        if ~isempty(r), up(r) = true; end
    end
    ch = false;
    for r = find(up)'
        k = find(strcmp(ord, M.members.tube{r})); if isempty(k) || k == numel(ord), continue, end
        M.members.tube{r} = ord{k + 1}; ch = true;
    end
    if ~ch, break, end
end
end
function s = flipName(s, cen)
if any(strcmp(cen, s)), return, end
if endsWith(s, '_'), s = s(1:end - 1); else, s = [s '_']; end
end
