% removable MH braces: FE variants (welded / split check / single-bolt hinges / ball joints / braces absent)
n = Ms.allNodes; uB = (n.CT - n.MB) / norm(n.CT - n.MB); s1 = 68; s2 = 40; JU = n.MB + s1 * uB; JL = n.CT - s2 * uB;
hl = (n.M3 - n.MB) / norm(n.M3 - n.MB); n1 = cross(uB, hl); n1 = n1 / norm(n1); n2 = cross(uB, [0 0 1]); n2 = n2 / norm(n2); mir = [1 -1 1];
fprintf('brace u %s L %.2f | JU %s | JL %s | pin-pin %.2f\n', mat2str(round(uB, 4)), norm(n.CT - n.MB), mat2str(round(JU, 2)), mat2str(round(JL, 2)), norm(JL - JU));
fprintf('bolt axis upper n1 %s | lower n2 %s | angle between %.1f deg | brace-to-hoop-leg 3D %.2f deg\n', mat2str(round(n1, 4)), mat2str(round(n2, 4)), acosd(abs(n1 * n2')), acosd(uB * hl'));
Mp = bfeSplit(Ms, 'MB', 'CT', 'JU', JU); Mp = bfeSplit(Mp, 'JU', 'CT', 'JL', JL);
relH = struct('lab', {'JU-JL', 'JU-JL', 'JU_-JL_', 'JU_-JL_'}, 'end', {1, 2, 1, 2}, 'type', 'hinge', 'axis', {n1, n2, n1 .* mir, n2 .* mir});
relB = struct('lab', {'JU-JL', 'JU-JL', 'JU_-JL_', 'JU_-JL_'}, 'end', {1, 2, 1, 2}, 'type', 'ball', 'axis', []);
Mx = Ms; Mx.members = Mx.members(~(strcmp(Mx.members.a, 'MB') & strcmp(Mx.members.b, 'CT')), :);
VV = {'V0 r6.2 welded braces', Ms, []; 'V1 split at the pins, welded (check)', Mp, []; 'V2 one bolt per end (hinge about the bolt axis)', Mp, relH; 'V3 ball joint at both pins (no moment at all)', Mp, relB; 'V4 braces absent', Mx, []};
res = cell(size(VV, 1), 1); isPairF = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
for k = 1:size(VV, 1)
    M = VV{k, 2}; rel = VV{k, 3}; F = bfeBuild(M); T = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, rel)}));
    Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); Tn = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, rel)}));
    so2 = so; so2.rel = rel; Q = bfeGussetCredit(mhbStrength(M, IN.S, carN, so2)); gt = Q.gtable; isP = ismember(Q.role, {'engine'}) | ismember(gt.tube, {'LNK', 'LNKB', 'ENG'});
    res{k} = struct('name', VV{k, 1}, 'K', T.K, 'Kn', Tn.K, 'Q', Q, 'zero', [T.zeroModes Tn.zeroModes], 'ok', Q.ok, 'T', T);
    fprintf('\n%-50s K %.1f (%+.1f, %+.2f %%)  engine out %.1f (%+.1f, %+.2f %%)  zero modes %d/%d  FE ok %d  FAIL %d  gusset members %d  hot ends %d  worst utilG (tubes) %.3f\n', VV{k, 1}, T.K, T.K - r62.R.K, 100 * (T.K / r62.R.K - 1), Tn.K, Tn.K - r62.Rn.K, 100 * (Tn.K / r62.Rn.K - 1), ...
        T.zeroModes, Tn.zeroModes, Q.ok, nnz(strcmp(gt.status, 'FAIL') & ~isP), nnz(strcmp(gt.status, 'gusset') & ~isP), sum(gt.hotEnds(strcmp(gt.status, 'gusset') & ~isP)), max(gt.utilG(~isP)));
    [tf, loc] = ismember(gt.member, g0.member); d = zeros(height(gt), 1); d(tf) = gt.utilG(tf) - g0.utilG(loc(tf)); du = zeros(height(gt), 1); du(tf) = gt.util(tf) - g0.util(loc(tf));
    chg = find(tf & ~strcmp(gt.status, g0.status(max(loc, 1)))); for j = chg', fprintf('   status change %s: %s -> %s (utilG %.3f -> %.3f, util %.3f -> %.3f)\n', gt.member{j}, g0.status{loc(j)}, gt.status{j}, g0.utilG(loc(j)), gt.utilG(j), g0.util(loc(j)), gt.util(j)); end
    [~, o] = sort(abs(d), 'descend'); fprintf('   largest utilG changes: '); for j = o(1:8)', fprintf('%s %.3f->%.3f  ', gt.member{j}, gt.utilG(j) - d(j), gt.utilG(j)); end, fprintf('\n');
    [~, o] = sort(du, 'descend'); fprintf('   largest end-util rises: '); for j = o(1:8)', fprintf('%s %.3f->%.3f  ', gt.member{j}, gt.util(j) - du(j), gt.util(j)); end, fprintf('\n');
    bt = Q.table; [tb, lb] = ismember(Q.lab, bt.member); bu = zeros(numel(Q.lab), 1); bu(tb) = bt.buckling(lb(tb)); [bm, jb] = max(bu .* ~isP); fprintf('   worst buckling util %.3f (%s)\n', bm, Q.lab{jb});
end
save(fullfile(MH, 'mhb_variants.mat'), 'res', 'VV', 'JU', 'JL', 'n1', 'n2', 'uB', 's1', 's2');
