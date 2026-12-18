% FB correction, convergence check: front hoop top corner as a polygon on the R150 arc (6 chords), FH brace on the arc
yc = 44.675; zc = 554; Rr = 150; x0 = fb0(1); arcP = @(a) [x0, yc + Rr * cosd(a), zc + Rr * sind(a)];
FBw = {'FB5 arc in 6 chords, FB on the arc at z 672.5', asind((672.5 - zc) / Rr); 'FB6 arc in 6 chords, FB at the T 3.12.2 limit z 669.0', asind((669 - zc) / Rr); 'FB7 arc in 6 chords, FB higher: z 690 (29 mm below the top surface)', asind((690 - zc) / Rr)};
T0f = mhbTorsion(bfeBuild(Ms)); sh = T0f.members; hoopF = {'F8-FB', 'F8_-FB_', 'FB-FT', 'FB_-FT_', 'FT-FT_', 'BT-FB', 'BT_-FB_'};
fprintf('r6.2 torsion strain-energy shares: '); for j = 1:numel(hoopF), r = strcmp(sh.member, hoopF{j}); fprintf('%s %.3f (bending %.2f)  ', hoopF{j}, sh.share(r), sh.bending(r)); end, fprintf('\n   front hoop above F8 + FH braces: %.3f of the total\n', sum(sh.share(ismember(sh.member, hoopF))));
resFB2 = cell(3, 1);
for k = 1:3
    aF = FBw{k, 2}; M = bfeSplit(Ms, 'F8', 'FB', 'FA', arcP(0)); p = arcP(aF); r = strcmp(M.nodes.name, 'FB'); M.nodes.x(r) = p(1); M.nodes.y(r) = p(2); M.nodes.z(r) = p(3); M.allNodes.FB = p;
    M = bfeSplit(M, 'FA', 'FB', 'FA1', arcP(aF / 3)); M = bfeSplit(M, 'FA1', 'FB', 'FA2', arcP(2 * aF / 3));
    M = bfeSplit(M, 'FB', 'FT', 'FA3', arcP(aF + (90 - aF) / 3)); M = bfeSplit(M, 'FA3', 'FT', 'FA4', arcP(aF + 2 * (90 - aF) / 3));
    F = bfeBuild(M); T = mhbTorsion(F); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Tn = mhbTorsion(bfeBuild(Mn));
    Q = bfeGussetCredit(mhbStrength(M, IN.S, carN, so)); gt = Q.gtable; isP = ismember(Q.role, {'engine'}) | ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}); bt = Q.table;
    fprintf('\n%-66s FB %s  K %.1f (%+.1f, %+.2f %%)  engine out %.1f (%+.1f, %+.2f %%)  FAIL %d  gusset members %d  hot ends %d  worst utilG %.3f\n', FBw{k, 1}, mat2str(round(p, 2)), T.K, T.K - r62.R.K, 100 * (T.K / r62.R.K - 1), Tn.K, Tn.K - r62.Rn.K, 100 * (Tn.K / r62.Rn.K - 1), ...
        nnz(strcmp(gt.status, 'FAIL') & ~isP), nnz(strcmp(gt.status, 'gusset') & ~isP), sum(gt.hotEnds(strcmp(gt.status, 'gusset') & ~isP)), max(gt.utilG(~isP)));
    nb2 = {'BT-FB', 'BT_-FB_', 'F8-FA', 'F8_-FA_', 'FA-FA1', 'FA1-FA2', 'FA2-FB', 'FB-FA3', 'FA3-FA4', 'FA4-FT', 'FA_-FA1_', 'FA2_-FB_', 'FB_-FA3_', 'FA4_-FT_', 'FT-FT_', 'BT-BT_', 'BT-F8', 'BT_-F8_', 'BT-BX', 'BT_-BX', 'F7-F8', 'F7_-F8_', 'F8-M8', 'F8_-M8_', 'PL-F8', 'PL_-F8_', 'F1-FL1', 'F1_-FL1_'};
    for j = 1:numel(nb2), r = find(strcmp(gt.member, nb2{j})); if isempty(r), continue, end, rb = find(strcmp(bt.member, nb2{j})); fprintf('   %-12s  %-4s  end util %6.3f  utilG %6.3f  %-7s  buckling %6.3f  N %6.0f  M %6.1f\n', nb2{j}, gt.tube{r}, gt.util(r), gt.utilG(r), gt.status{r}, bt.buckling(rb), bt.Nmax_N(rb), bt.Mmax_Nm(rb)); end
    g1 = Q0.gtable; [tf, loc] = ismember(gt.member, g1.member); chg = find(tf & ~strcmp(gt.status, g1.status(max(loc, 1)))); for j = chg', fprintf('   status change %s: %s -> %s (utilG %.3f -> %.3f, end util %.3f -> %.3f)\n', gt.member{j}, g1.status{loc(j)}, gt.status{j}, g1.utilG(loc(j)), gt.utilG(j), g1.util(loc(j)), gt.util(j)); end
    sh = T.members; q = startsWith(sh.member, {'F8-FA', 'F8_-FA', 'FA', 'FB', 'FT-FT_', 'BT-FB', 'BT_-FB_'}); fprintf('   strain-energy share of the front hoop above F8 + FH braces: %.3f\n', sum(sh.share(q)));
    hb = F.X(F.id.FB, :) - F.X(F.id.BT, :); fprintf('   FH brace BT-FB: length %.1f, plan angle to X %.2f deg, FB below FH top surface %.1f mm\n', norm(hb), atan2d(hb(2), hb(1)), 719 - p(3));
    resFB2{k} = struct('name', FBw{k, 1}, 'K', T.K, 'Kn', Tn.K, 'gt', gt, 'p', p);
end
save(fullfile(MH, 'mhb_FB_correction.mat'), 'resFB', 'FBv', 'resFB2', 'FBw');
% also: the removable-brace result on top of the FB-corrected frame (do the two changes interact?)
aF = FBw{1, 2}; M = bfeSplit(Mp, 'F8', 'FB', 'FA', arcP(0)); p = arcP(aF); r = strcmp(M.nodes.name, 'FB'); M.nodes.x(r) = p(1); M.nodes.y(r) = p(2); M.nodes.z(r) = p(3); M.allNodes.FB = p;
M = bfeSplit(M, 'FA', 'FB', 'FA1', arcP(aF / 3)); M = bfeSplit(M, 'FA1', 'FB', 'FA2', arcP(2 * aF / 3)); M = bfeSplit(M, 'FB', 'FT', 'FA3', arcP(aF + (90 - aF) / 3)); M = bfeSplit(M, 'FA3', 'FT', 'FA4', arcP(aF + 2 * (90 - aF) / 3));
for kk = 1:3, rl = {[], relH, relB}; nmv = {'welded', 'hinge', 'ball'}; F = bfeBuild(M); T = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, rl{kk})})); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); Tn = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, rl{kk})}));
    fprintf('FB5 frame + MH braces %s: K %.1f, engine out %.1f\n', nmv{kk}, T.K, Tn.K); end
