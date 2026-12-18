function [M, out, hist] = msSize(I, car, M, LCs, opts, so)
%MSSIZE Mass-study copy of frame2/r6Size2 (18 Nov 2026, runs/_dev/mass). Same strength screen (bfeStrength + bfeGussetCredit),
% same upsizing loop; with so empty it returns exactly what r6Size2 returns. Extra switches (so):
%   so.ladder     upsizing ladder, small -> large (default {'N','C','B','A'} = r6Size2). A tube name that is not on the ladder
%                 (e.g. a dedicated hoop tube 'H', the LNK legs) is never resized.
%   so.oneRung    true: a member row climbs ONE rung per pass. r6Size2 steps a mirrored row once for EACH failing side in the
%                 same pass, so a row whose left and right elements both fail jumps two rungs (N -> B) without C ever being
%                 screened. Default false (= r6Size2).
%   so.noGusset   true: a member that passes only WITH the gusset credit is upsized as well while it has a rung above it
%                 (members on the top rung or off the ladder keep the gusset credit). Implies oneRung.
%   so.gussetKg   kg per hot end (default 0.040 = r6Size2: one 80 x 1.6 plate per hot end)
% PLATE / ENGINE stand-ins are never upsized, never counted as failures and are not tube mass (as r6Size2).
if nargin < 5 || isempty(opts), opts = struct(); end
if nargin < 6 || isempty(so), so = struct(); end
ord = gf(so, 'ladder', {'N', 'C', 'B', 'A'}); noG = gf(so, 'noGusset', false); gkg = gf(so, 'gussetKg', 0.040);
one = gf(so, 'oneRung', false) || noG;
st = struct('cases', LCs); f = fieldnames(opts); for k = 1:numel(f), st.(f{k}) = opts.(f{k}); end
hist = zeros(0, 4); rho = 7.85e-6;
for pass = 1:gf(so, 'maxPass', 8)
    F = bfeBuild(M); isP = ismember(F.cls(:), {'plate', 'engine'});
    Q = bfeGussetCredit(bfeStrength(M, I.S, car, st)); gt = Q.gtable;
    [~, loc] = ismember(gt.member, F.lab(:)); tube = loc > 0; tube(tube) = ~isP(loc(tube));   % tubes only (no plates, no engine tie)
    fail = strcmp(gt.status, 'FAIL') & tube; gus = strcmp(gt.status, 'gusset') & tube;
    A = pi / 4 * (F.D.^2 - (F.D - 2 * F.t).^2); mt = sum(rho * A(~isP) .* F.L(~isP));
    hist(end + 1, :) = [pass, nnz(fail), nnz(gus), mt]; %#ok<AGROW>
    need = fail; if noG, need = fail | gus; end
    if ~any(need), break, end
    ch = false; cen = M.centreNames; done = false(height(M.members), 1);
    for e = find(need)'
        p = strsplit(gt.member{e}, '-'); a = p{1}; b = p{2};
        r = find((strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a)), 1);
        if isempty(r), a2 = fl(a, cen); b2 = fl(b, cen);
            r = find(strcmp(M.members.mirror, 'y') & ((strcmp(M.members.a, a2) & strcmp(M.members.b, b2)) | (strcmp(M.members.a, b2) & strcmp(M.members.b, a2))), 1); end
        if isempty(r), continue, end
        if one && done(r), continue, end
        k = find(strcmp(ord, M.members.tube{r})); if isempty(k) || k == numel(ord), continue, end
        M.members.tube{r} = ord{k + 1}; ch = true; done(r) = true;
    end
    if ~ch, break, end
end
out = struct('fail', nnz(fail), 'nGusset', nnz(gus), 'gusset_kg', gkg * sum(gt.hotEnds(gus)), 'tube_kg', mt, 'plate_m', sum(F.L(isP)) / 1000, ...
    'worst', max([0; gt.utilG(tube)]), 'Q', Q, 'passes', size(hist, 1), 'hot', sum(gt.hotEnds(gus)));
end
function s = fl(s, cen)
if any(strcmp(cen, s)), return, end
if endsWith(s, '_'), s = s(1:end - 1); else, s = [s '_']; end
end
function v = gf(s, f, d), if isfield(s, f), v = s.(f); else, v = d; end, end
