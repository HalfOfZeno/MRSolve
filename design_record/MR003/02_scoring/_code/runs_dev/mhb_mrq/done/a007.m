% (1) pin forces of the removable braces in the 14 cases; (2) eigenvalue check of the 7th 'zero mode'; (3) FB correction (front hoop brace node on the bent hoop centre line)
isD = strcmp(Q0.kind, 'design'); fac = 1.5 + (1.15 - 1.5) * isD; nC = numel(Q0.cases); JF = struct();
for k = [2 3 4]
    Q = res{k}.Q; fprintf('\n=== %s: brace element JU-JL end forces (N, N m); N + tension; Vw in the lug plane across the brace; Vn along the bolt; T about the brace; Mn about the bolt; Mw about the in-plane normal\n', res{k}.name);
    for sd = 1:2
        lb = 'JU-JL'; a1 = n1; a2 = n2; if sd == 2, lb = 'JU_-JL_'; a1 = n1 .* mir; a2 = n2 .* mir; end
        e = find(strcmp(Q.lab, lb)); xa = Q.X(Q.E(e, 1), :); xb = Q.X(Q.E(e, 2), :); ex = (xb - xa) / norm(xb - xa); ref = [0 0 1]; if abs(dot(ex, ref)) > 0.9, ref = [0 1 0]; end
        ey = cross(ref, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez]; w1 = cross(ex, a1); w2 = cross(ex, a2); T = zeros(nC, 11);
        for c = 1:nC
            fl = Q.R.elForce(e, :, c)'; V = lam' * [0; fl(8); fl(9)]; m1 = lam' * fl(4:6); m2 = lam' * fl(10:12);
            T(c, :) = [fl(7), V' * w1', V' * a1', V' * w2', V' * a2', fl(10) / 1e3, m1' * a1' / 1e3, m1' * w1' / 1e3, m2' * a2' / 1e3, m2' * w2' / 1e3, fac(c)];
        end
        fprintf(' %s\n  case    N      upper: Vw     Vn   | lower: Vw     Vn   |   T    | upper: Mn     Mw   | lower: Mn     Mw   | factor\n', lb);
        for c = 1:nC, fprintf('  %2d  %7.0f  %7.0f %7.0f  %7.0f %7.0f  %6.1f  %6.1f %6.1f  %6.1f %6.1f   %.2f\n', c, T(c, :)); end
        Tf = T(:, 1:10) .* T(:, 11); fprintf('  factored envelope: tension %.0f, compression %.0f, |pin in-plane| upper %.0f lower %.0f, |Vn| upper %.0f lower %.0f, |T| %.1f, |Mw| upper %.1f lower %.1f, |Mn| upper %.1f lower %.1f\n', ...
            max(Tf(:, 1)), min(Tf(:, 1)), max(hypot(Tf(:, 1), Tf(:, 2))), max(hypot(Tf(:, 1), Tf(:, 4))), max(abs(Tf(:, 3))), max(abs(Tf(:, 5))), max(abs(Tf(:, 6))), max(abs(Tf(:, 8))), max(abs(Tf(:, 10))), max(abs(Tf(:, 7))), max(abs(Tf(:, 9))));
        JF.(sprintf('v%d_s%d', k, sd)) = T;
    end
end
save(fullfile(MH, 'mhb_pinforces.mat'), 'JF', 'fac');
% ---- (2) eigenvalues
for k = [1 4 5], M = VV{k, 2}; F = bfeBuild(M); Em = 200e3; Gm = Em / 2.6; nN = size(F.X, 1); K = zeros(6 * nN);
    C = mhbRelease(F.X, F.E, F.lab, VV{k, 3});
    for e = 1:size(F.E, 1), [kg, kl, Tr] = bfeElement(F.X(F.E(e, 1), :), F.X(F.E(e, 2), :), F.A(e), F.I(e), F.J(e), Em, Gm); if ~isempty(C{e}), Cr = C{e}; kl = kl - kl * Cr * ((Cr' * kl * Cr) \ (Cr' * kl)); kg = Tr' * kl * Tr; end
        d = [6 * F.E(e, 1) - 5:6 * F.E(e, 1), 6 * F.E(e, 2) - 5:6 * F.E(e, 2)]; K(d, d) = K(d, d) + kg; end
    [Vv, ev] = eig((K + K') / 2); ev = diag(ev); [~, o] = sort(abs(ev)); fprintf('%s: smallest |eig| / max: %s\n', VV{k, 1}, mat2str(abs(ev(o(1:9)))' / max(abs(ev)), 3));
    v7 = Vv(:, o(7)); tr = reshape(v7, 6, [])'; [~, j] = sort(vecnorm(tr(:, 1:3), 2, 2), 'descend'); fprintf('   mode 7 largest translations at: %s\n', strjoin(F.names(j(1:5)), ' '));
end
% ---- (3) FB correction on a shadow model
yArc = @(z) 44.675 + sqrt(150^2 - (z - 554)^2); zA = 672.5; zB = 704 + 15 - 50; fb0 = Ms.allNodes.FB;
fprintf('\nFB as modelled %s; bent FH centre line at z %.1f: |y| %.2f (offset %.2f mm); T 3.12.2 limit point z %.1f: |y| %.2f\n', mat2str(fb0, 6), zA, yArc(zA), fb0(2) - yArc(zA), zB, yArc(zB));
mv = @(M, p) setFB(M, p); 
FBv = {'FB0 r6.2 as modelled (FB at |y| 194.675)', [], false; 'FB1 FB on the centre line, same z 672.5', [fb0(1) yArc(zA) zA], false; 'FB2 FB at the T 3.12.2 limit (50 mm below the top surface)', [fb0(1) yArc(zB) zB], false; ...
       'FB3 as FB1 + tangent node FA (hoop leg straight to z 554)', [fb0(1) yArc(zA) zA], true; 'FB4 as FB2 + tangent node FA', [fb0(1) yArc(zB) zB], true};
nb = {'BT-FB', 'BT_-FB_', 'F8-FB', 'F8_-FB_', 'F8-FA', 'F8_-FA_', 'FA-FB', 'FA_-FB_', 'FB-FT', 'FB_-FT_', 'FT-FT_', 'BT-BT_', 'BT-F8', 'BT_-F8_', 'BT-PL', 'BT_-PL_', 'BT-BX', 'BT_-BX_', 'BB-BT', 'BB_-BT_', 'F7-F8', 'F7_-F8_', 'F8-M8', 'F8_-M8_', 'PL-F8', 'PL_-F8_'}; resFB = cell(5, 1);
for k = 1:size(FBv, 1)
    M = Ms; p = FBv{k, 2};
    if ~isempty(p)
        if FBv{k, 3}, M = bfeSplit(M, 'F8', 'FB', 'FA', [fb0(1) fb0(2) 554]); end
        r = strcmp(M.nodes.name, 'FB'); M.nodes.x(r) = p(1); M.nodes.y(r) = p(2); M.nodes.z(r) = p(3); M.allNodes.FB = p;
    end
    F = bfeBuild(M); T = mhbTorsion(F); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Tn = mhbTorsion(bfeBuild(Mn));
    Q = bfeGussetCredit(mhbStrength(M, IN.S, carN, so)); gt = Q.gtable; isP = ismember(Q.role, {'engine'}) | ismember(gt.tube, {'LNK', 'LNKB', 'ENG'});
    resFB{k} = struct('name', FBv{k, 1}, 'K', T.K, 'Kn', Tn.K, 'gt', gt, 'tab', Q.table);
    ib = find(strcmp(F.lab, 'BT-FB')); hv = F.X(F.E(ib, 2), :) - F.X(F.E(ib, 1), :);
    fprintf('\n%-58s K %.1f (%+.1f, %+.2f %%)  engine out %.1f (%+.1f, %+.2f %%)  FAIL %d  gusset members %d  hot ends %d  worst utilG %.3f  | BT-FB length %.1f, warn %d\n', FBv{k, 1}, T.K, T.K - r62.R.K, 100 * (T.K / r62.R.K - 1), Tn.K, Tn.K - r62.Rn.K, 100 * (Tn.K / r62.Rn.K - 1), ...
        nnz(strcmp(gt.status, 'FAIL') & ~isP), nnz(strcmp(gt.status, 'gusset') & ~isP), sum(gt.hotEnds(strcmp(gt.status, 'gusset') & ~isP)), max(gt.utilG(~isP)), norm(hv), numel(F.warn));
    for j = 1:numel(F.warn), if contains(F.warn{j}, {'FB', 'FA'}), fprintf('   warn: %s\n', F.warn{j}); end, end
    bt = Q.table; fprintf('   member        tube  util(end)  utilG   status   buckling   Nmax_N   Mmax_Nm\n');
    for j = 1:numel(nb), r = find(strcmp(gt.member, nb{j})); if isempty(r), continue, end, rb = find(strcmp(bt.member, nb{j}));
        fprintf('   %-12s  %-4s  %7.3f  %7.3f   %-7s  %7.3f  %7.0f  %7.1f\n', nb{j}, gt.tube{r}, gt.util(r), gt.utilG(r), gt.status{r}, bt.buckling(rb), bt.Nmax_N(rb), bt.Mmax_Nm(rb)); end
    if k > 1, g1 = resFB{1}.gt; [tf, loc] = ismember(gt.member, g1.member); chg = find(tf & ~strcmp(gt.status, g1.status(max(loc, 1)))); for j = chg', fprintf('   status change %s: %s -> %s (utilG %.3f -> %.3f, end util %.3f -> %.3f)\n', gt.member{j}, g1.status{loc(j)}, gt.status{j}, g1.utilG(loc(j)), gt.utilG(j), g1.util(loc(j)), gt.util(j)); end
        d = zeros(height(gt), 1); d(tf) = gt.utilG(tf) - g1.utilG(loc(tf)); [~, o] = sort(abs(d), 'descend'); fprintf('   largest utilG changes: '); for j = o(1:10)', fprintf('%s %.3f->%.3f  ', gt.member{j}, gt.utilG(j) - d(j), gt.utilG(j)); end, fprintf('\n'); end
end
save(fullfile(MH, 'mhb_FB_correction.mat'), 'resFB', 'FBv');
