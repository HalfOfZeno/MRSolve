% c002: two more candidates, then the full member table of C3 (FL1-XN-M8 + FL1-F8) for the skeleton columns
M6c = M5c; r = rw; r.a = {'FL1'}; r.b = {'F8'}; M6c.members = [M6c.members; r];
M8c = M3c; M8c.members = M8c.members(~(strcmp(M8c.members.a, 'FL1') & strcmp(M8c.members.b, 'FL1_')), :);
CW = {'C6 + FL1-F8 and FL1-XN (strut to the SIS diagonal)', M6c; 'C8 = C3 without the cross tube FL1-FL1_', M8c; 'C3 + FL1-XN-M8 and FL1-F8', M3c}; resW = cell(3, 1);
for v = 1:3
    M = CW{v, 2}; F = bfeBuild(M); T = mhbTorsion(F); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Tn = mhbTorsion(bfeBuild(Mn));
    Q = bfeGussetCredit(mhbStrength(M, IN.S, carN, so)); gt = Q.gtable; isP = ismember(Q.role, {'engine'}) | ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}); [~, lb] = ismember(gt.member, Q.table.member); buck = Q.table.buckling(lb);
    fprintf('\n=== %s: added tube %.3f kg | K %.1f, engine out %.1f | 14 cases: FAIL %d, gusset members %d, hot ends %d, worst U_STATIC %.3f, worst U_BUCKLING %.3f\n', CW{v, 1}, Q.massTube - R63{2}.Q.massTube, T.K, Tn.K, nnz(strcmp(gt.status, 'FAIL') & ~isP), nnz(strcmp(gt.status, 'gusset') & ~isP), sum(gt.hotEnds(strcmp(gt.status, 'gusset') & ~isP)), max(gt.utilG(~isP)), max(buck(~isP)));
    sx = so; sx.extra = ex; sx.extraOnly = true; sx.noDriver = true; QX = bfeGussetCredit(mhbStrengthX(M, IN.S, carN, sx)); isPx = ismember(QX.role, {'engine'}) | ismember(QX.gtable.tube, {'LNK', 'LNKB', 'ENG'});
    uE2 = QX.utilEnd / 1.15; uE2(isPx, :, :) = 0; uE = squeeze(max(uE2, [], 2)); uT = QX.utilTip / 1.15; uT(isPx, :) = 0; bu = QX.butil / 2; bu(isPx, :) = 0;
    fprintf('   lap 13 kN (58.5 / 45 / 65 deg), driver mass out: worst sigma/305 at a node %s, with gussets %s, buckling SF 1 %s | x 1.5 (19.5 kN): node %.2f, gusset %.2f, buckling %.2f\n', mat2str(round(max(uE, [], 1), 2)), mat2str(round(max(uT, [], 1), 2)), mat2str(round(max(bu, [], 1), 2)), 1.5 * max(uE(:)), 1.5 * max(uT(:)), 1.5 * max(bu(:)));
    mE = max(uE, [], 2); mT = max(uT, [], 2); [~, o] = sort(mE, 'descend'); fprintf('      top (node, gusset tip at 13 kN): '); for j = o(1:10)', fprintf('%s %.2f %.2f; ', QX.lab{j}, mE(j), mT(j)); end, fprintf('\n');
    Fq = bfeBuild(M); ue14 = max(Q.utilEnd, [], 3); ueB = max(uE2, [], 3) * 1.5; fprintf('      ends over 1.0 at 19.5 kN that are not hot in the 14 cases: ');
    for e = find(any(ueB > 1, 2))', for en = 1:2, if ueB(e, en) > 1 && ue14(e, en) <= 1, [~, ni] = min(vecnorm(Fq.X - QX.X(QX.E(e, en), :), 2, 2)); fprintf('%s@%s %.2f; ', QX.lab{e}, Fq.names{ni}, ueB(e, en)); end, end, end, fprintf('\n');
    resW{v} = struct('name', CW{v, 1}, 'M', M, 'Q', Q, 'K', T.K, 'Kn', Tn.K, 'buck', buck, 'uE', uE, 'uT', uT, 'bu', bu, 'ueB', ueB);
    if v == 3
        fprintf('C3 hot ends (14 cases): '); for e = find(any(ue14 > 1, 2) & ~isP)', for en = 1:2, if ue14(e, en) > 1, [~, ni] = min(vecnorm(Fq.X - Q.X(Q.E(e, en), :), 2, 2)); fprintf('%s@%s %.3f; ', Q.lab{e}, Fq.names{ni}, ue14(e, en)); end, end, end, fprintf('\n');
        fprintf('C3TABLE member,tube,L,endUtil,U_STATIC,status,hot,U_BUCKLING,belt19p5_node,belt19p5_gusset\n');
        for j = find(~isP)', fprintf('C3ROW %s,%s,%d,%.4f,%.4f,%s,%d,%.4f,%.3f,%.3f\n', gt.member{j}, gt.tube{j}, gt.L(j), gt.util(j), gt.utilG(j), gt.status{j}, gt.hotEnds(j), buck(j), 1.5 * mE(j), 1.5 * mT(j)); end
    end
end
save(fullfile(MH, 'mhb_r6p3_lapbelt2.mat'), 'resW', 'CW');
