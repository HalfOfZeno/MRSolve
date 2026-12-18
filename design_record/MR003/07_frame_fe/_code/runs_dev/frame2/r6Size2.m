function [M, out, hist] = r6Size2(I, car, M, LCs, opts)
%R6SIZE2 (as r6Size; engine stand-ins excluded too) Sizing with gusset credit for r6 models (18 Nov 2026, SHADOW frame2): as bfeSizeLoopG, but PLATE stand-ins
% (cls plate: carrier plates, boss gussets) are never upsized, never counted as failures and are not tube mass.
% out: fail, nGusset (members), gusset_kg (one 80 x 1.6 gusset per hot end), tube_kg (tubes only), plate_m (stand-in length),
%      worst (utilG of tubes), Q (last screen). hist rows: pass, fail, gusseted, tube kg.
if nargin < 5, opts = struct(); end
ord = {'N', 'C', 'B', 'A'}; so = struct('cases', LCs); f = fieldnames(opts); for k = 1:numel(f), so.(f{k}) = opts.(f{k}); end
hist = zeros(0, 4); rho = 7.85e-6;
for pass = 1:8
    F = bfeBuild(M); nF = numel(F.lab); isP = ismember(F.cls(:), {'plate', 'engine'});
    Q = bfeGussetCredit(bfeStrength(M, I.S, car, so)); gt = Q.gtable;
    [~, loc] = ismember(gt.member, F.lab(:)); tube = loc > 0; tube(tube) = ~isP(loc(tube));   % tubes only (no plates, no engine tie)
    fail = strcmp(gt.status, 'FAIL') & tube; gus = strcmp(gt.status, 'gusset') & tube;
    A = pi / 4 * (F.D.^2 - (F.D - 2 * F.t).^2); mt = sum(rho * A(~isP) .* F.L(~isP));
    hist(end + 1, :) = [pass, nnz(fail), nnz(gus), mt]; %#ok<AGROW>
    if ~any(fail), break, end
    ch = false; cen = M.centreNames; stepped = false(height(M.members), 1);   % 19 Nov: one size step per row per pass
    for e = find(fail)'
        p = strsplit(gt.member{e}, '-'); a = p{1}; b = p{2};
        r = find((strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a)), 1);
        if isempty(r), a2 = fl(a, cen); b2 = fl(b, cen);
            r = find(strcmp(M.members.mirror, 'y') & ((strcmp(M.members.a, a2) & strcmp(M.members.b, b2)) | (strcmp(M.members.a, b2) & strcmp(M.members.b, a2))), 1); end
        if isempty(r) || stepped(r), continue, end
        k = find(strcmp(ord, M.members.tube{r})); if isempty(k) || k == numel(ord), continue, end
        M.members.tube{r} = ord{k + 1}; ch = true; stepped(r) = true;
    end
    if ~ch, break, end
end
out = struct('fail', nnz(fail), 'nGusset', nnz(gus), 'gusset_kg', 0.080 * sum(gt.hotEnds(gus)), 'tube_kg', mt, 'plate_m', sum(F.L(isP)) / 1000, 'worst', max([0; gt.utilG(tube)]), 'Q', Q, 'passes', size(hist, 1));
end
function s = fl(s, cen)
if any(strcmp(cen, s)), return, end
if endsWith(s, '_'), s = s(1:end - 1); else, s = [s '_']; end
end
