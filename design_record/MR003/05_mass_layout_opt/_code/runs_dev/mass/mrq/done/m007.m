rehash; diary off;
P = @(nm, r) fprintf('%-34s ok %d f %d tube %.3f hot %2d m1 %.3f m2 %.3f K %6.1f pts1 %.3f pts2 %.3f buck %.2f v %d%d%d pk %d %s\n', nm, r.ok, r.fail, r.tube_kg, r.hot, r.mass1, r.mass2, r.K, r.pts1, r.pts2, r.buck, r.views, r.pickFail, r.err);
% ---- bulkhead lowered to 350 mm overall + diagonal removed (T 3.17.7 priced) ----
n = B.Mbase.allNodes; dh = (n.BT(3) - n.BB(3) + B.Mbase.tubes.B(1)) - 350; I5b = I5; I5b.S.bh.z1 = I5.S.bh.z1 - dh;
Mlo = msBuild(I5b, B.sel, mounts0, B.legs); Mnd = msBuild(I5b, [B.sel, {'noBhDiag'}], mounts0, B.legs);
fprintf('dh %.3f mm; BT z %.3f -> %.3f; overall height now %.3f; diagonal row present %d / %d\n', dh, n.BT(3), Mnd.allNodes.BT(3), Mnd.allNodes.BT(3) - Mnd.allNodes.BB(3) + Mnd.tubes.B(1), ...
    any(strcmp(Mlo.members.a, 'BB') & strcmp(Mlo.members.b, 'BT_')), any(strcmp(Mnd.members.a, 'BB') & strcmp(Mnd.members.b, 'BT_')));
r0 = msEval(B.Mbase, I5, car5, LC5, opt); P('baseline (r6Size2 sizing)', r0);
ra = msEval(Mlo, I5b, car5, LC5, opt); P('BT lowered, diagonal kept', ra);
rb = msEval(Mnd, I5b, car5, LC5, opt); P('BT lowered, diagonal removed', rb);
fprintf('  lever (r6Size2 sizing): d kg1 %+.3f d kg2 %+.3f dK %+.1f dpts1 %+.3f dpts2 %+.3f\n', rb.mass1 - r0.mass1, rb.mass2 - r0.mass2, rb.K - r0.K, rb.pts1 - r0.pts1, rb.pts2 - r0.pts2);
% ---- candidates, with and without the diagonal ----
a4 = {{'PT','CU'}, 'all'; {'BB','BF'; 'BF','F1_'}, 'keepR'; {'PL','F7'}, 'keepL'};
a5 = {{'DHa','DHb'}, 'all'; {'PT','CU'}, 'all'; {'BB','BF'; 'BF','F1_'}, 'keepL'; {'PL','F7'}, 'keepL'};
G = load(fullfile(F2,'ie_revG_plenum.mat')); ko = ko5; ko.ie(19).P = G.PG; CAND = struct('name', {}, 'I', {}, 'M0', {}, 'so', {}, 'r', {}, 'clear', {});
def = {'C4  H30, with diagonal', B.Mbase, I5, [30 2], [], a4; 'C5  H30+S12.7, with diagonal', B.Mbase, I5, [30 2], [12.7 0.889], a5; ...
       'C4n H30, no diagonal (BT low)', Mnd, I5b, [30 2], [], a4; 'C5n H30+S12.7, no diagonal', Mnd, I5b, [30 2], [12.7 0.889], a5; 'C0n stock tubes, no diag, no removal', Mnd, I5b, [], [], cell(0, 2)};
for k = 1:size(def, 1)
    [M, so] = msTubes(def{k, 2}, def{k, 4}, def{k, 5}); a = def{k, 6}; for j = 1:size(a, 1), M = msRemove(M, a{j, 1}, a{j, 2}); end
    r = msEval(M, def{k, 3}, car5, LC5, opt, so); P(def{k, 1}, r); fprintf('    %s | gusset members %d\n', r.tubeCount, r.nG);
    CAND(end + 1) = struct('name', def{k, 1}, 'I', def{k, 3}, 'M0', M, 'so', so, 'r', r, 'clear', []); %#ok<SAGROW>
end
% ---- greedy on the no-diagonal model, hoop 30 x 2 (4 sizes) ----
[M, so] = msTubes(Mnd, [30 2], []); EVn = @(M) msEval(M, I5b, car5, LC5, opt, so); t = tic; Gn = msGreedy(M, EVn, 'H30 noDiag', fullfile(MS, 'greedy_log.txt'));
fprintf('--- greedy, H30, no diagonal, BT lowered (%.0f s) ---\n', toc(t));
for q = 1:numel(Gn), r = Gn(q).r; fprintf('%2d %-28s tube %.3f hot %2d m1 %.3f m2 %.3f K %6.1f pts1 %.3f pts2 %.3f\n', Gn(q).step, Gn(q).action, r.tube_kg, r.hot, r.mass1, r.mass2, r.K, r.pts1, r.pts2); end
[~, ib] = max(arrayfun(@(g) g.r.pts2, Gn)); rg = msEval(Gn(ib).M0, I5b, car5, LC5, opt, so);
CAND(end + 1) = struct('name', sprintf('C4g H30, no diagonal, greedy step %d', Gn(ib).step), 'I', I5b, 'M0', Gn(ib).M0, 'so', so, 'r', rg, 'clear', []);
% ---- lever 6 on C4: per gusseted row, one rung up if that lowers tube + pair gussets ----
c = CAND(1); M = c.M0; rc = c.r; fprintf('--- gusset vs upsize on C4 (0.080 kg per hot end) ---\n');
for pass = 1:2, ch = false; g = rc.gt(strcmp(rc.gt.status, 'gusset'), :);
    for e = 1:height(g), p = strsplit(g.member{e}, '-'); q = find((strcmp(M.members.a, p{1}) & strcmp(M.members.b, p{2})) | (strcmp(M.members.a, p{2}) & strcmp(M.members.b, p{1})), 1);
        if isempty(q), continue, end
        k = find(strcmp(c.so.ladder, rc.Ms.members.tube{q})); if isempty(k) || k == numel(c.so.ladder), continue, end
        Mt = M; Mt.members.tube{q} = c.so.ladder{k + 1}; rt = msEval(Mt, c.I, car5, LC5, opt, c.so);
        if rt.ok && rt.mass2 < rc.mass2 - 1e-6, fprintf('  %s %s -> %s: m2 %.3f -> %.3f (hot %d -> %d, K %.1f)\n', g.member{e}, rc.Ms.members.tube{q}, c.so.ladder{k + 1}, rc.mass2, rt.mass2, rc.hot, rt.hot, rt.K); M = Mt; rc = rt; ch = true; break, end
    end
    if ~ch, break, end
end
P('C4u C4 + upsizes instead of pairs', rc); CAND(end + 1) = struct('name', 'C4u H30, with diagonal, gusset/upsize split', 'I', c.I, 'M0', M, 'so', c.so, 'r', rc, 'clear', []);
% ---- clearances + member / tube listing ----
for k = 1:numel(CAND)
    c = CAND(k); if ~c.r.ok, continue, end
    Rc = bfeR3Solve(c.r.Ms, c.I.S, ko); T = Rc.clear; T = T(~ismember(T.cls, {'plate', 'engine', 'mount'}), :);
    mg = min([T.engineMargin_mm, T.ieMargin_mm, T.rearMargin_mm], [], 2); bad = T(mg < 0, :); CAND(k).clear = Rc.clear;
    s = ''; for j = 1:height(bad), s = [s sprintf('%s(%s) %.1f/%.1f/%.1f; ', bad.member{j}, bad.tube{j}, bad.engineMargin_mm(j), bad.ieMargin_mm(j), bad.rearMargin_mm(j))]; end %#ok<AGROW>
    fprintf('CLEAR %s: min eng %.1f ie %.1f rear %.1f | negative (eng/ie/rear): %s\n', c.name, min(T.engineMargin_mm), min(T.ieMargin_mm), min(T.rearMargin_mm), s);
    Tm = c.r.Ms.members; s = ''; for j = 1:height(Tm), if ~ismember(Tm.cls{j}, {'plate', 'engine'}) && ~strcmp(Tm.tube{j}, c.M0.members.tube{j}), s = [s sprintf('%s-%s %s>%s; ', Tm.a{j}, Tm.b{j}, c.M0.members.tube{j}, Tm.tube{j})]; end, end %#ok<AGROW>
    fprintf('   upsized: %s\n', s);
    g = c.r.gt(strcmp(c.r.gt.status, 'gusset'), :); fprintf('   gussets: %s\n', strjoin(strcat(g.member, '(', cellstr(num2str(g.hotEnds)), ')')', ' '));
end
Rb = bfeR3Solve(r0.Ms, I5.S, ko); T = Rb.clear; T = T(~ismember(T.cls, {'plate', 'engine', 'mount'}), :); mg = min([T.engineMargin_mm, T.ieMargin_mm, T.rearMargin_mm], [], 2); bad = T(mg < 0, :);
fprintf('CLEAR baseline: negative: %s\n', strjoin(strcat(bad.member, '(', cellstr(num2str(bad.engineMargin_mm)), ')')', ' '));
S6 = load(fullfile(MS, 'mass_greedy.mat')); GR = S6.GR; S7 = load(fullfile(MS, 'mass_sets.mat')); SET = S7.SET;
save(fullfile(MS, 'mass_results.mat'), 'CAND', 'GR', 'Gn', 'SET', 'r0', 'ra', 'rb', 'I5b', 'dh');
