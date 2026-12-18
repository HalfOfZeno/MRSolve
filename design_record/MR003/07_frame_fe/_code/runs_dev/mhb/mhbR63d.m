% mhbR63d.m (20 Nov 2026, SHADOW runs/_dev/mhb; queue job e053) - r6.3d = r6.3c + BX-PU / BX-PU_ at 31.75 x 2.108 (lead: "B: r6.3d tube"); FE with the F05C hardpoints, the true-mass RB cases (e049 LCn),
% pinned front bosses, rack link, S1 / F1 aero mounts; pass rules (0 FAIL, all hot ends gusseted, K >= r6.3c); r6p3d_final.mat (struct r63d) + member / hot-end CSVs for the skeleton writer.
D3 = struct(); D3.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(D3.R0); addpath(fullfile(D3.R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(D3.R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(D3.R0, 'runs', '_dev', 'mhb'), '-begin'); rehash path;
D3.MF = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\tabs_r6p3b';
C = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3c_final.mat')), 'r63c'); r62 = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62'); ref = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'mhb', 'mhb_r6p3b_light1.mat'), 'ref'), 'ref');
LCn = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'mhb', 'final', 'e049_loads.mat'), 'LCn'), 'LCn'); hpC = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'pullrod', 'F05C_seed.mat'), 'pr_hpS'), 'pr_hpS'); carX = r62.car; carX.geometry.hpFront = hpC;
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
res = struct();
for v = 1:2
    M = C.Ms; if v == 2, r = isPair(M, 'BX', 'PU') | isPair(M, 'BX', 'PU_'); fprintf('BX-PU rows %d: %s -> A (31.75 x 2.108); class %s\n', nnz(r), strjoin(unique(M.members.tube(r))', ','), strjoin(unique(M.members.cls(r))', ',')); M.members.tube(r) = {'A'}; end
    F = bfeBuild(M); so = struct('chain', true, 'Sy', 305, 'aero', C.aero, 'cases', LCn, 'rackNode', 'RS', 'rel', C.rel); Q = bfeGussetCredit(mhbStrength(M, r62.I.S, carX, so));
    T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, C.rel)})); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, C.rel(end - 2:end))}));
    gt = Q.gtable; [~, lb_] = ismember(gt.member, Q.table.member); bu = Q.table.buckling(lb_); isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'});
    q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'}); tube = ref.tubeKg + sum(7.85e-6 * F.A(q) .* F.L(q)) - ref.mnh; hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT);
    ue = max(Q.utilEnd, [], 3); H = {}; for e = find(any(ue > 1, 2))', j = find(strcmp(gt.member, Q.lab{e}), 1); if isempty(j) || ~isT(j), continue, end, for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(F.X - Q.X(Q.E(e, en), :), 2, 2)); H(end + 1, :) = {Q.lab{e}, F.names{ni}, ue(e, en), gt.status{j}}; end, end, end %#ok<SAGROW>
    u = @(m) gt.utilG(find(strcmp(gt.member, m), 1)); tg = {'r6.3c + F05C (reference)', 'r6.3d (BX-PU 31.75 x 2.108) + F05C'};
    fprintf('\n%s: tubes %.3f + gussets %.2f (%d hot) = %.3f kg | K %.1f / %.1f | FAIL %d | worst %.3f | buckling %.3f | BX-PU %.3f / %.3f | PL-PU %.3f / %.3f\n  hot ends: %s\n', tg{v}, tube, 0.08 * hot, hot, tube + 0.08 * hot, T1.K, T2.K, nf, max(gt.utilG(isT)), max(bu(isT)), u('BX-PU'), u('BX-PU_'), u('PL-PU'), u('PL_-PU_'), ...
        strjoin(cellfun(@(a, b, c, d) sprintf('%s@%s %.2f (%s)', a, b, c, d), H(:, 1), H(:, 2), H(:, 3), H(:, 4), 'UniformOutput', false)', '; '));
    res(v).M = M; res(v).Q = Q; res(v).T1 = T1; res(v).T2 = T2; res(v).tube = tube; res(v).hot = hot; res(v).nf = nf; res(v).H = H; res(v).bu = bu; res(v).isT = isT; res(v).F = F;
end
R = res(2); P = struct('FAIL0', R.nf == 0, 'allHotGusseted', all(strcmp(R.H(:, 4), 'gusset')), 'K_ge_r63c', R.T1.K >= C.K - 0.05 && R.T2.K >= C.Kn - 0.05); fprintf('\npass rules r6.3d: %s\n', jsonencode(P));
gt = R.Q.gtable; fid = fopen(fullfile(D3.MF, 'r6p3d_fe_members.csv'), 'w'); fprintf(fid, 'member,a,b,cls,tube,OD,wall,U_STATIC,U_BUCKLING,hot_ends,status\n');
for e = 1:numel(R.F.lab), j = find(strcmp(gt.member, R.F.lab{e}), 1); if isempty(j), continue, end, fprintf(fid, '%s,%s,%s,%s,%s,%.2f,%.4f,%.4f,%.4f,%d,%s\n', R.F.lab{e}, R.F.names{R.F.E(e, 1)}, R.F.names{R.F.E(e, 2)}, R.F.cls{e}, R.F.tube{e}, R.F.D(e), R.F.t(e), gt.utilG(j), R.bu(j), gt.hotEnds(j), gt.status{j}); end; fclose(fid);
fid = fopen(fullfile(D3.MF, 'r6p3d_hot_ends.csv'), 'w'); fprintf(fid, 'member,node,end_util\n'); for j = 1:size(R.H, 1), fprintf(fid, '%s,%s,%.3f\n', R.H{j, 1:3}); end; fclose(fid);
if all(struct2array(P))
    r63d = C; r63d.name = 'r6.3d (20 Nov 2026: r6.3c + BX-PU / BX-PU_ 31.75 x 2.108; F05C front actuation; true-mass RB cases)'; r63d.Ms = R.M; dm = setdiff(r62.Ms.members.cls, r62.Me.members.cls); Me = R.M; Me.members = Me.members(~ismember(Me.members.cls, dm), :); r63d.Me = Me;
    r63d.R = R.T1; r63d.Rn = R.T2; r63d.K = R.T1.K; r63d.Kn = R.T2.K; r63d.hot = R.hot; r63d.tubeKg = R.tube; r63d.o.Q = R.Q; r63d.o.fail = R.nf; r63d.o.nGusset = R.hot; r63d.o.gusset_kg = 0.08 * R.hot; r63d.o.tube_kg = R.tube; r63d.o.worst = max(gt.utilG(R.isT)); r63d.gq = gt; r63d.car = carX; r63d.cases = LCn; r63d.source = 'runs/_dev/mhb/mhbR63d.m (job e053)';
    save(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3d_final.mat'), 'r63d'); fprintf('saved r6p3d_final.mat; frame mass %.3f kg (r6.3c %.3f)\n', R.tube + 0.08 * R.hot, C.tubeKg + 0.08 * C.hot);
else, fprintf('r6.3d does NOT pass: nothing saved\n'); end
