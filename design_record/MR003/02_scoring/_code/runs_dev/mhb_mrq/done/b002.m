% b002: r6.3 = r6.2 + FB on the bent front hoop + FL1-FL1_ (B) + HR-HR_ (C); 14 cases + torsion test, two idealisations of the front hoop top
fb0 = Ms.allNodes.FB; yc = 44.675; zc = 554; Rr = 150; x0 = fb0(1); arcP = @(a) [x0, yc + Rr * cosd(a), zc + Rr * sind(a)];
pFB = [x0 136.641 672.5]; aF = asind((672.5 - zc) / Rr); pHR = [1218.0856 241.1689 916];
nm63 = {'r6.3 A: as the skeleton (hoop top as chords F8-FB-FT)', 'r6.3 B: front hoop bend in 6 chords on the R150 arc (reference)'}; R63 = cell(2, 1); g0 = Q0.gtable; b0 = Q0.table;
short = @(s) regexprep(regexprep(regexprep(regexprep(s, ' \(lap sim peak[^)]*\)', ''), 'Curb strike 3.0 g vertical \+ 2.0 g lateral inboard \(one wheel\)', 'Curb'), 'Bump 3.0 g vertical \(one wheel\)', 'Bump'), 'Combined braking \+ lateral \(friction ellipse, 45 deg\)', 'Brake+lat');
for v = 1:2
    M = Ms;
    if v == 2, M = bfeSplit(M, 'F8', 'FB', 'FA', arcP(0)); end
    r = strcmp(M.nodes.name, 'FB'); M.nodes.x(r) = pFB(1); M.nodes.y(r) = pFB(2); M.nodes.z(r) = pFB(3); M.allNodes.FB = pFB;
    if v == 2
        M = bfeSplit(M, 'FA', 'FB', 'FA1', arcP(aF / 3)); M = bfeSplit(M, 'FA1', 'FB', 'FA2', arcP(2 * aF / 3));
        M = bfeSplit(M, 'FB', 'FT', 'FA3', arcP(aF + (90 - aF) / 3)); M = bfeSplit(M, 'FA3', 'FT', 'FA4', arcP(aF + 2 * (90 - aF) / 3));
    end
    M = bfeSplit(M, 'M3', 'MB', 'HR', pHR);
    rw = Ms.members(end, :); rw.a = {'FL1'}; rw.b = {'FL1_'}; rw.mirror = {'n'}; rw.cls = {'strength'}; rw.tube = {'B'}; rw.note = {'r6.3 lap / anti-submarine belt tube'}; M.members = [M.members; rw];
    rw.a = {'HR'}; rw.b = {'HR_'}; rw.cls = {'mount'}; rw.tube = {'C'}; rw.note = {'r6.3 head restraint tube'}; M.members = [M.members; rw];
    F = bfeBuild(M); T = mhbTorsion(F); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Tn = mhbTorsion(bfeBuild(Mn));
    Q = bfeGussetCredit(mhbStrength(M, IN.S, carN, so)); gt = Q.gtable; bt = Q.table; isP = ismember(Q.role, {'engine'}) | ismember(gt.tube, {'LNK', 'LNKB', 'ENG'});
    [~, lb] = ismember(gt.member, bt.member); buck = bt.buckling(lb); [tf, loc] = ismember(gt.member, g0.member); l1 = max(loc, 1); [~, l0b] = ismember(gt.member, b0.member); l0b = max(l0b, 1);
    hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & ~isP)); hot0 = sum(g0.hotEnds(strcmp(g0.status, 'gusset')));
    fprintf('\n=== %s\n K %.1f (r6.2 %.1f, %+.1f %%)   engine out %.1f (r6.2 %.1f, %+.1f %%)   zero modes %d/%d   warnings %d\n', nm63{v}, T.K, r62.R.K, 100 * (T.K / r62.R.K - 1), Tn.K, r62.Rn.K, 100 * (Tn.K / r62.Rn.K - 1), T.zeroModes, Tn.zeroModes, numel(F.warn));
    for j = 1:numel(F.warn), fprintf('   warn: %s\n', F.warn{j}); end
    fprintf(' FAIL %d   gusset members %d   hot ends %d (r6.2: %d)   worst utilG %.3f   worst buckling %.3f (%s)   tube mass %.3f kg (r6.2 %.3f)   FE ok %d, max residual %.1e\n', nnz(strcmp(gt.status, 'FAIL') & ~isP), nnz(strcmp(gt.status, 'gusset') & ~isP), hot, hot0, max(gt.utilG(~isP)), max(buck(~isP)), gt.member{find(buck == max(buck(~isP)), 1)}, Q.massTube, Q0.massTube, Q.ok, max(Q.residualRel));
    chg = find(tf & ~strcmp(gt.status, g0.status(l1)) & ~isP); for j = chg', fprintf('   VERDICT CHANGE %s: %s -> %s (U_STATIC %.3f -> %.3f, end util %.3f -> %.3f)\n', gt.member{j}, g0.status{loc(j)}, gt.status{j}, g0.utilG(loc(j)), gt.utilG(j), g0.util(loc(j)), gt.util(j)); end
    chh = find(tf & gt.hotEnds ~= g0.hotEnds(l1) & ~isP); for j = chh', fprintf('   hot ends change %s: %d -> %d (end util %.3f -> %.3f)\n', gt.member{j}, g0.hotEnds(loc(j)), gt.hotEnds(j), g0.util(loc(j)), gt.util(j)); end
    d = zeros(height(gt), 1); d(tf) = gt.utilG(tf) - g0.utilG(loc(tf)); big = find(abs(d) > 0.02 & ~isP); [~, o] = sort(abs(d(big)), 'descend'); fprintf('   U_STATIC changes > 0.02 (members that exist in r6.2): '); for j = big(o)', fprintf('%s %.3f->%.3f  ', gt.member{j}, gt.utilG(j) - d(j), gt.utilG(j)); end, fprintf('\n');
    db = zeros(height(gt), 1); db(tf) = buck(tf) - b0.buckling(l0b(tf)); big = find(abs(db) > 0.01 & ~isP); fprintf('   U_BUCKLING changes > 0.01: '); for j = big', fprintf('%s %.3f->%.3f  ', gt.member{j}, buck(j) - db(j), buck(j)); end, fprintf('\n');
    newm = find(~tf & ~isP); want = find(~isP & (~tf | contains(gt.member, {'FB', 'FT', 'FL1', 'HR', 'M3', 'MB', 'MT', 'BT', 'F8', 'F7', 'F1', 'CT'})));
    fprintf('   %-12s %-4s %5s %8s %8s %-7s %8s %7s %7s  %-22s %-18s %8s %8s\n', 'member', 'tube', 'L', 'endUtil', 'U_STATIC', 'status', 'U_BUCKL', 'Nmax_N', 'Mmax_Nm', 'static case', 'buckling case', 'r62_US', 'r62_UB');
    for j = want', rb = lb(j); if tf(j), s0 = sprintf('%8.3f %8.3f', g0.utilG(loc(j)), b0.buckling(l0b(j))); else, s0 = '     new      new'; end
        fprintf('   %-12s %-4s %5d %8.3f %8.3f %-7s %8.3f %7.0f %7.1f  %-22s %-18s %s\n', gt.member{j}, gt.tube{j}, gt.L(j), gt.util(j), gt.utilG(j), gt.status{j}, buck(j), bt.Nmax_N(rb), bt.Mmax_Nm(rb), short(bt.utilCase{rb}), short(bt.bucklingCase{rb}), s0); end
    R63{v} = struct('name', nm63{v}, 'M', M, 'K', T.K, 'Kn', Tn.K, 'Q', Q, 'T', T, 'buck', buck);
    % full member table to CSV
    fid = fopen(fullfile(MH, sprintf('r6p3_members_model%c.csv', 'A' + v - 1)), 'w'); fprintf(fid, 'member,tube,L_mm,end_util,U_STATIC,status,hot_ends,U_BUCKLING,Nmax_N,Mmax_Nm,static_case,buckling_case,r62_U_STATIC,r62_U_BUCKLING,r62_status\n');
    for j = find(~isP)', rb = lb(j); if tf(j), s0 = sprintf('%.4f,%.4f,%s', g0.utilG(loc(j)), b0.buckling(l0b(j)), g0.status{loc(j)}); else, s0 = ',,new'; end
        fprintf(fid, '%s,%s,%d,%.4f,%.4f,%s,%d,%.4f,%.0f,%.1f,%s,%s,%s\n', gt.member{j}, gt.tube{j}, gt.L(j), gt.util(j), gt.utilG(j), gt.status{j}, gt.hotEnds(j), buck(j), bt.Nmax_N(rb), bt.Mmax_Nm(rb), short(bt.utilCase{rb}), short(bt.bucklingCase{rb}), s0); end
    fclose(fid);
    sh = T.members; fprintf('   torsion strain-energy share: FL1-FL1_ %.4f, HR-HR_ %.4f, BT-FB %.3f + BT_-FB_ %.3f\n', sh.share(strcmp(sh.member, 'FL1-FL1_')), sh.share(strcmp(sh.member, 'HR-HR_')), sh.share(strcmp(sh.member, 'BT-FB')), sh.share(strcmp(sh.member, 'BT_-FB_')));
    disp(T.massByTube);
end
% which of the three changes moves K: one at a time on model B base
M = R63{2}.M; for dropm = {'FL1', 'HR'}, Mx1 = M; Mx1.members = Mx1.members(~(strcmp(Mx1.members.a, dropm{1}) & strcmp(Mx1.members.b, [dropm{1} '_'])), :); Tx = mhbTorsion(bfeBuild(Mx1)); fprintf('model B without %s-%s_: K %.1f\n', dropm{1}, dropm{1}, Tx.K); end
save(fullfile(MH, 'mhb_r6p3.mat'), 'R63', 'nm63');
% rule text for the report
t = fileread(fullfile(MH, 'rules', 'FSAE_Rules_2027_V1.txt')); Lr = splitlines(string(t)); for j = 1421:1458, if strlength(strtrim(Lr(j))) > 0, disp(Lr(j)); end, end
k = find(contains(Lr, 'kN') & (contains(Lr, 'arness') | contains(Lr, 'elt'))); for j = k', disp(j + ": " + Lr(j)); end
k = find(contains(Lr, 'Boundary') | contains(Lr, 'Fixed displacement')); for j = k(1:min(end, 12))', disp(j + ": " + Lr(j)); end
