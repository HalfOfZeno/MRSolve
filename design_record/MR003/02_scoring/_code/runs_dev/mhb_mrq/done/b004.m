% b004: removable main hoop braces on r6.3 (model B, FB 108.068 / 689.946). Double-lug joints, one M10 on the tube centre line (FS T 3.16.4).
% pins JU = MB + 90 mm, JL = CT - 65 mm along the brace; stubs MB-JU, JL-CT and the link JU-JL in 30 x 2.0 (stock H)
M3 = R63{2}.M; Qb = R63{2}.Q; gB = Qb.gtable; Kb = R63{2}.K; Kbn = R63{2}.Kn; n = M3.allNodes; uB = (n.CT - n.MB) / norm(n.CT - n.MB); s1 = 90; s2 = 65; JU = n.MB + s1 * uB; JL = n.CT - s2 * uB; mir = [1 -1 1];
hl = (n.M3 - n.MB) / norm(n.M3 - n.MB); n1 = cross(uB, hl); n1 = n1 / norm(n1); n2 = cross(uB, [0 0 1]); n2 = n2 / norm(n2);
fprintf('brace u %s L %.2f | JU %s | JL %s | pin-pin %.2f | n1 %s | n2 %s | n1^n2 %.1f deg | brace-hoop leg %.2f deg | brace-vertical %.2f deg\n', mat2str(round(uB, 5)), norm(n.CT - n.MB), mat2str(round(JU, 3)), mat2str(round(JL, 3)), norm(JL - JU), mat2str(round(n1, 5)), mat2str(round(n2, 5)), acosd(abs(n1 * n2')), acosd(uB * hl'), acosd(abs(uB(3))));
Mp = bfeSplit(M3, 'MB', 'CT', 'JU', JU); Mp = bfeSplit(Mp, 'JU', 'CT', 'JL', JL); isB = @(M, a, b) strcmp(M.members.a, a) & strcmp(M.members.b, b);
MpH = Mp; MpH.members.tube(isB(MpH, 'MB', 'JU') | isB(MpH, 'JU', 'JL') | isB(MpH, 'JL', 'CT')) = {'H'};
relH = struct('lab', {'JU-JL', 'JU-JL', 'JU_-JL_', 'JU_-JL_'}, 'end', {1, 2, 1, 2}, 'type', 'hinge', 'axis', {n1, n2, n1 .* mir, n2 .* mir});
relP = struct('lab', {'JU-JL', 'JU-JL', 'JU_-JL_', 'JU_-JL_'}, 'end', {1, 2, 1, 2}, 'type', 'hinge', 'axis', {n1, n1, n1 .* mir, n1 .* mir});
relB = struct('lab', {'JU-JL', 'JU-JL', 'JU_-JL_', 'JU_-JL_'}, 'end', {1, 2, 1, 2}, 'type', 'ball', 'axis', []);
Mx = M3; Mx.members = Mx.members(~isB(Mx, 'MB', 'CT'), :);
VB = {'W0 r6.3 welded braces 31.75 x 1.245', M3, []; 'W1 stubs + link 30 x 2.0, joints rigid (upper bound)', MpH, []; 'W2 one M10 per end, bolt axes n1 (upper) / n2 (lower)', MpH, relH; ...
      'W3 one M10 per end, both bolt axes n1 (parallel forks)', MpH, relP; 'W4 ball joints at both pins (lower bound of the bolted brace)', MpH, relB; 'W5 braces removed (maintenance state, not a running condition)', Mx, []};
resB = cell(size(VB, 1), 1); isD = strcmp(Qb.kind, 'design'); fac = 1.5 + (1.15 - 1.5) * isD; nC = numel(Qb.cases);
for k = 1:size(VB, 1)
    M = VB{k, 2}; rel = VB{k, 3}; F = bfeBuild(M); T = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, rel)}));
    Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); Tn = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, rel)}));
    so2 = so; so2.rel = rel; Q = bfeGussetCredit(mhbStrength(M, IN.S, carN, so2)); gt = Q.gtable; bt = Q.table; isP = ismember(Q.role, {'engine'}) | ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}); [~, lb] = ismember(gt.member, bt.member); buck = bt.buckling(lb);
    resB{k} = struct('name', VB{k, 1}, 'K', T.K, 'Kn', Tn.K, 'Q', Q, 'T', T);
    fprintf('\n%-62s K %.1f (%+.1f, %+.2f %%)  engine out %.1f (%+.1f, %+.2f %%)  zero modes %d/%d  FAIL %d  gusset members %d  hot ends %d  worst U_STATIC %.3f  worst U_BUCKLING %.3f (%s)  tube mass %+.3f kg\n', VB{k, 1}, T.K, T.K - Kb, 100 * (T.K / Kb - 1), Tn.K, Tn.K - Kbn, 100 * (Tn.K / Kbn - 1), ...
        T.zeroModes, Tn.zeroModes, nnz(strcmp(gt.status, 'FAIL') & ~isP), nnz(strcmp(gt.status, 'gusset') & ~isP), sum(gt.hotEnds(strcmp(gt.status, 'gusset') & ~isP)), max(gt.utilG(~isP)), max(buck(~isP)), gt.member{find(buck == max(buck(~isP)), 1)}, Q.massTube - Qb.massTube);
    [tf, loc] = ismember(gt.member, gB.member); l1 = max(loc, 1); d = zeros(height(gt), 1); d(tf) = gt.utilG(tf) - gB.utilG(loc(tf)); du = zeros(height(gt), 1); du(tf) = gt.util(tf) - gB.util(loc(tf));
    chg = find(tf & (~strcmp(gt.status, gB.status(l1)) | gt.hotEnds ~= gB.hotEnds(l1)) & ~isP); for j = chg', fprintf('   VERDICT / HOT-END CHANGE %s: %s (%d) -> %s (%d) (U_STATIC %.3f -> %.3f, end util %.3f -> %.3f)\n', gt.member{j}, gB.status{loc(j)}, gB.hotEnds(loc(j)), gt.status{j}, gt.hotEnds(j), gB.utilG(loc(j)), gt.utilG(j), gB.util(loc(j)), gt.util(j)); end
    [~, o] = sort(abs(d) .* ~isP, 'descend'); fprintf('   largest U_STATIC changes: '); for j = o(1:10)', fprintf('%s %.3f->%.3f  ', gt.member{j}, gt.utilG(j) - d(j), gt.utilG(j)); end, fprintf('\n');
    [~, o] = sort(du .* ~isP, 'descend'); fprintf('   largest end-util rises: '); for j = o(1:6)', fprintf('%s %.3f->%.3f  ', gt.member{j}, gt.util(j) - du(j), gt.util(j)); end, fprintf('\n');
    nw = find(~tf & ~isP); for j = nw', fprintf('   %-10s %-3s L %4d  end util %.3f  U_STATIC %.3f  %-6s U_BUCKLING %.4f  Nmax %5.0f N  Mmax %5.1f N m\n', gt.member{j}, gt.tube{j}, gt.L(j), gt.util(j), gt.utilG(j), gt.status{j}, buck(j), bt.Nmax_N(lb(j)), bt.Mmax_Nm(lb(j))); end
    if k == 1, e = find(ismember(Q.lab, {'MB-CT', 'MB_-CT_'})); N = Q.R.tension(e, :); fprintf('   welded brace axial N (unfactored, 14 cases): L %s | R %s\n   factored max tension %.0f N, compression %.0f N\n', mat2str(round(N(1, :))), mat2str(round(N(2, :))), max(max(N .* fac)), min(min(N .* fac))); end
    if ismember(k, [2 3 4 5])
        for sd = 1:2
            lbn = 'JU-JL'; a1 = n1; a2 = n2; if k == 4, a2 = n1; end; if sd == 2, lbn = 'JU_-JL_'; a1 = a1 .* mir; a2 = a2 .* mir; end
            e = find(strcmp(Q.lab, lbn)); xa = Q.X(Q.E(e, 1), :); xb = Q.X(Q.E(e, 2), :); ex = (xb - xa) / norm(xb - xa); ref = [0 0 1]; ey = cross(ref, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez]; w1 = cross(ex, a1); w2 = cross(ex, a2); Tt = zeros(nC, 10);
            for c = 1:nC, fl = Q.R.elForce(e, :, c)'; V = lam' * [0; fl(8); fl(9)]; m1 = lam' * fl(4:6); m2 = lam' * fl(10:12);
                Tt(c, :) = [fl(7), V' * w1', V' * a1', V' * w2', V' * a2', fl(10) / 1e3, m1' * a1' / 1e3, m1' * w1' / 1e3, m2' * a2' / 1e3, m2' * w2' / 1e3]; end
            Tf = Tt .* fac(:); [~, ct] = max(Tf(:, 1)); [~, cc] = min(Tf(:, 1));
            fprintf('   %-8s factored pin loads: tension %.0f N (case %d), compression %.0f N (case %d); resultant in the lug plane upper %.0f / lower %.0f N; along the bolt upper %.0f / lower %.0f N; torque about the brace %.1f N m; moment carried by the lug pair (about the in-plane normal) upper %.1f / lower %.1f N m; about the bolt upper %.1f / lower %.1f N m\n', lbn, ...
                max(Tf(:, 1)), ct, min(Tf(:, 1)), cc, max(hypot(Tf(:, 1), Tf(:, 2))), max(hypot(Tf(:, 1), Tf(:, 4))), max(abs(Tf(:, 3))), max(abs(Tf(:, 5))), max(abs(Tf(:, 6))), max(abs(Tf(:, 8))), max(abs(Tf(:, 10))), max(abs(Tf(:, 7))), max(abs(Tf(:, 9))));
        end
    end
    if k == 3, sh = T.members; fprintf('   torsion strain-energy shares (top 14): '); for j = 1:14, fprintf('%s %.3f  ', sh.member{j}, sh.share(j)); end, fprintf('\n'); q = ismember(sh.member, {'MB-JU', 'JU-JL', 'JL-CT', 'MB_-JU_', 'JU_-JL_', 'JL_-CT_'}); fprintf('   braces (both sides) share %.4f\n', sum(sh.share(q))); end
    if k == 1, sh = T.members; q = ismember(sh.member, {'MB-CT', 'MB_-CT_'}); fprintf('   welded braces share of the torsion strain energy %.4f (axial %.2f bending %.2f torsion %.2f)\n', sum(sh.share(q)), sh.axial(find(q, 1)), sh.bending(find(q, 1)), sh.torsion(find(q, 1))); end
end
% ---- lightest fix for the K loss: one stock step up on one member pair at a time, hinge models W2 and W3 (no node moves)
kgm = @(p) 7.85e-6 * pi / 4 * (p(1)^2 - (p(1) - 2 * p(2))^2) * 1000; tb = MpH.tubes; cand = {'CT', 'M8', 'B'; 'CT', 'CU', 'B'; 'M8', 'CU', 'B'; 'HR', 'HR_', 'B'; 'HR', 'HR_', 'H'; 'M1', 'CU', 'B'; 'CU', 'PM', 'B'; 'M3', 'M3_', 'A'; 'FL1', 'FL1_', 'H'; 'MB', 'JU', 'A'};
fprintf('\nfix candidates (hinge models): member pair, tube -> tube, added kg, K / engine-out K for W2 and W3, N m/deg per kg (engine out, W2)\n');
for c = 1:size(cand, 1)
    r = isB(MpH, cand{c, 1}, cand{c, 2}); if ~any(r), fprintf('   %s-%s not found\n', cand{c, 1}, cand{c, 2}); continue, end
    old = MpH.members.tube{find(r, 1)}; F0 = bfeBuild(MpH); Lm = sum(F0.L(ismember(F0.lab, {[cand{c, 1} '-' cand{c, 2}], [cand{c, 1} '_-' cand{c, 2} '_']}))); if strcmp(cand{c, 1}, 'MB'), r = r | isB(MpH, 'JU', 'JL') | isB(MpH, 'JL', 'CT'); Lm = 2 * norm(n.CT - n.MB); end
    dm = Lm / 1000 * (kgm(tb.(cand{c, 3})) - kgm(tb.(old))); out = zeros(1, 4); rl = {relH, relP};
    for h = 1:2, M = MpH; M.members.tube(r) = cand(c, 3); F = bfeBuild(M); T = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, rl{h})})); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); Tn = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, rl{h})})); out(2 * h - 1:2 * h) = [T.K Tn.K]; end
    fprintf('   %-4s-%-4s %s -> %s  %+.3f kg  W2 %.1f / %.1f   W3 %.1f / %.1f   %+.1f N m/deg per kg\n', cand{c, 1}, cand{c, 2}, old, cand{c, 3}, dm, out, (out(2) - resB{3}.Kn) / dm);
end
save(fullfile(MH, 'mhb_r6p3_removable.mat'), 'resB', 'VB', 'JU', 'JL', 'n1', 'n2', 'uB', 's1', 's2');
