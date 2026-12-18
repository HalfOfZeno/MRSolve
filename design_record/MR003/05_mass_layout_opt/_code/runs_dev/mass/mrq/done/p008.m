% p008: front tabs at t = 10 (re-run of p007), clearances, extra checks -> ED2 (saved)
c7 = fileread('runs\_dev\mass\mrq\done\p007.m'); c7 = strrep(c7, 'tT = 12;', 'tT = 10;'); T7 = evalc('eval(c7)'); L7 = splitlines(string(T7)); disp(char(L7(startsWith(L7, "FT-") | startsWith(L7, "   tab"))));
cp = ED.cp; ch = ED.chain; K = ko5.rearKO; out = 'runs\_dev\cadpack\engine_diff\';
% ---- lateral tubes where they cross the plate planes
lat = {'low L', [1689.3 255 159.8], [1729.3 64 68.7], 15.875, mean(cp.yL); 'high L', [1721.8 255 348.8], [1721.8 64 421], 12.7, mean(cp.yL); 'low R', [1689.3 -255 159.8], [1729.3 -116 68.7], 12.7, mean(cp.yR); 'high R', [1721.8 -255 348.8], [1721.8 -116 421], 12.7, mean(cp.yR)};
hole = {cp.FL, cp.FH, cp.FL, cp.FH}; LX = zeros(4, 3);
for k = 1:4, a = lat{k, 2}; b = lat{k, 3}; t = (lat{k, 5} - a(2)) / (b(2) - a(2)); p = a + t * (b - a); cs = abs(b(2) - a(2)) / norm(b - a); LX(k, :) = [p(1) p(3) lat{k, 4} / cs];
    fprintf('LATERAL %s crosses the plate plane at X %.1f Z %.1f (t=%.2f), section semi-axis %.1f; gap to the R16 lug %.1f mm\n', lat{k, 1}, p(1), p(3), t, lat{k, 4} / cs, norm(p([1 3]) - hole{k}) - 16 - lat{k, 4} / cs); end
postX = @(z) 1729.3 - 7.5 * (z - 68.7) / 352.3; fprintf('POST surface X at FH %.1f (gap to hole %.1f), at FL %.1f (gap %.1f)\n', postX(cp.FH(2)) - 15.875, postX(cp.FH(2)) - 15.875 - cp.FH(1), postX(cp.FL(2)) - 15.875, postX(cp.FL(2)) - 15.875 - cp.FL(1));
% ---- clearances
disc = @(c, r, n) polyshape(c(1) + r * cosd((0:n - 1) * 360 / n), c(2) + r * sind((0:n - 1) * 360 / n));
dseg = @(P, a, b) vecnorm(P - (a + min(max(((P - a) * (b - a)') / ((b - a) * (b - a)'), 0), 1) .* (b - a)), 2, 2);
flg = subtract(disc(ch.B, 62, 90), disc(ch.B, 34, 60));
sol = struct('name', {'CP-L plate', 'CP-R plate', 'ECC-L flange', 'ECC-R flange', 'FT-R tab', 'FT-L tab'}, 'pg', {cp.pg, cp.pg, flg, flg, ED.ft(1).pg, ED.ft(2).pg}, ...
    'y', {cp.yL, cp.yR, cp.yL(2) + [0 5], cp.yR(1) - [5 0], sort([ED.ft(1).P(2) ED.ft(1).yo]), sort([ED.ft(2).P(2) ED.ft(2).yo])}, ...
    'ex', {[cp.EC; cp.EL], [cp.EC; cp.EL], zeros(0, 2), zeros(0, 2), ED.ft(1).P([1 3]), ED.ft(2).P([1 3])}, 'exr', {17, 17, 0, 0, ED.ft(1).Rb + 3.5, ED.ft(2).Rb + 3.5});
cl = struct('name', {'engine cloud', 'diff (excl. r<=41 housing)', 'driven sprocket', 'chain belt', 'CV boots (all poses)', 'half shafts (all poses)'}, 'P', {ko5.cloud, K(1).P, K(2).P, K(3).P, vertcat(K(contains({K.name}, 'CV boot')).P), vertcat(K(contains({K.name}, 'half shaft')).P)}, 'r', {0, 0, 5, 8, 45, 15});
CLR = nan(numel(sol), numel(cl)); CLP = nan(numel(sol), numel(cl), 3);
for s = 1:numel(sol), S = sol(s); [bx, bz] = boundary(S.pg);
    for c = 1:numel(cl), P = cl(c).P; if c == 2, P = P(hypot(P(:, 1) - ch.DIF(1), P(:, 3) - ch.DIF(2)) > 41, :); end
        if c == 1, for q = 1:size(S.ex, 1), P = P(hypot(P(:, 1) - S.ex(q, 1), P(:, 3) - S.ex(q, 2)) > S.exr, :); end, end
        [xl, zl] = boundingbox(S.pg); m = P(:, 2) > S.y(1) - 90 & P(:, 2) < S.y(2) + 90 & P(:, 1) > xl(1) - 90 & P(:, 1) < xl(2) + 90 & P(:, 3) > zl(1) - 90 & P(:, 3) < zl(2) + 90; P = P(m, :); if isempty(P), CLR(s, c) = Inf; continue, end
        dxz = inf(size(P, 1), 1); for i = 1:numel(bx) - 1, if any(isnan([bx(i) bx(i + 1)])), continue, end; dxz = min(dxz, dseg(P(:, [1 3]), [bx(i) bz(i)], [bx(i + 1) bz(i + 1)])); end
        dxz(isinterior(S.pg, P(:, 1), P(:, 3))) = 0; dy = max(0, max(S.y(1) - P(:, 2), P(:, 2) - S.y(2))); [d, j] = min(hypot(dxz, dy) - cl(c).r); CLR(s, c) = d; CLP(s, c, :) = P(j, :);
    end
    fprintf('CLR %-13s Y %7.1f..%7.1f:', S.name, S.y); fprintf('  %s %.1f @%s;', strings(0)); for c = 1:numel(cl), fprintf('  [%s] %.1f @ %s', cl(c).name(1:6), CLR(s, c), mat2str(round(squeeze(CLP(s, c, :))'))); end; fprintf('\n');
end
% tubes and spacers against the engine cloud
C3 = ko5.cloud; tb = {'FT-R stub', ED.ft(1).M8, ED.ft(1).Ls, 15.875; 'FT-R strut', ED.ft(1).ME, ED.ft(1).Lt, 12.7; 'FT-L stub', ED.ft(2).M8, ED.ft(2).Ls, 15.875; 'FT-L strut', ED.ft(2).ME, ED.ft(2).Lt, 12.7; ...
    'spacer R upper', [1526.1 -74.1 511.2], [1526.1 -118 511.2], 14; 'spacer R lower', [1505.1 -65.7 253.5], [1505.1 -118 253.5], 14};
TC = zeros(size(tb, 1), 1); for k = 1:size(tb, 1), P = C3; if k > 4, P = P(P(:, 2) < tb{k, 2}(2) - 0.5, :); end; [d, j] = min(dseg(P, tb{k, 2}, tb{k, 3})); TC(k) = d - tb{k, 4}; fprintf('CLR %-14s engine cloud %.1f mm @ %s\n', tb{k, 1}, TC(k), mat2str(round(P(j, :)))); end
% engine cloud near the plate planes: how far outboard does the engine reach inside the plate outline?
for s = 1:2, P = C3(isinterior(cp.pg0, C3(:, 1), C3(:, 3)), :); if s == 1, fprintf('engine cloud inside the CP outline: max Y %.1f (left plate inner face %.1f)', max(P(:, 2)), cp.yL(1)); else, fprintf(', min Y %.1f (right plate inner face %.1f)\n', min(P(:, 2)), cp.yR(2)); end, end
ED.CLR = CLR; ED.CLP = CLP; ED.clNames = {cl.name}; ED.solNames = {sol.name}; ED.TC = TC; ED.tbNames = tb(:, 1); ED.LX = LX; ED.solY = vertcat(sol.y);
save([out 'ed_design.mat'], 'ED');
