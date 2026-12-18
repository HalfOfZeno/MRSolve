% mhbR63e.m (21 Nov 2026, SHADOW runs/_dev/mhb; queue job e057) - r6.3e = r6.3d + lead-approved details diff r0:
%   group A steering: TRI +-143.78 -> +-144.75 (tie inner point on the NARRco clevis pins; applied to the F05C hpFront used for the pickup loads), U3 / pinion / rack clamps (not FE);
%   group B / B2: EB_TAB_STUB, strut / stub ends on the FT tab faces (skeleton only: the FE keeps the links to the bosses, 12 mm tabs rigid), FW F1 bolts (not FE);
%   group D: NEW MEMBER DLa-DHb 25.4 x 1.245 (tube C), rear-plane diagonal for T 7.3.1;
%   tabs e055 (FDCP axis, FBCP ears +-31, FLRAI doubler 2.0) and rocker r1 (M12 pivot): tab level, no FE change (pivot / eye points unchanged).
% FE: F05C hardpoints, true-mass RB cases (r63d.cases = e049 LCn), pinned front bosses (r63d.rel), rack link, S1 / F1 aero mounts. Pass rules: 0 FAIL, all hot ends gusseted, K >= r6.3d (924.2 / 832.1).
% Outputs (runs/_dev only): frame2/r6p3e_final.mat (struct r63e, only if it passes), mhb/final/r6p3e_fe_members.csv, r6p3e_hot_ends.csv, r6p3e_engine_end_forces.csv, e057_r63e.mat.
D3 = struct(); D3.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(D3.R0); addpath(fullfile(D3.R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(D3.R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(D3.R0, 'runs', '_dev', 'mhb'), '-begin'); rehash path;
D3.OUT = fullfile(D3.R0, 'runs', '_dev', 'mhb', 'final');
C = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3d_final.mat')), 'r63d'); r62 = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62'); ref = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'mhb', 'mhb_r6p3b_light1.mat'), 'ref'), 'ref');
LCn = C.cases; isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
fprintf('r6.3d reference: K %.2f / %.2f, tubes %.3f, hot %d\n', C.K, C.Kn, C.tubeKg, C.hot);
hp0 = C.car.geometry.hpFront; fprintf('hpFront.tie fields: %s | inner0 %s\n', strjoin(fieldnames(hp0.tie)', ', '), mat2str(hp0.tie.inner0, 7));
res = struct();
for v = 1:2
    M = C.Ms; carX = C.car;
    if v == 2
        M.members(end + 1, :) = {'DLa', 'DHb', 'n', 'non-primary', 'C', 'r6.3e: rear-plane diagonal for T 7.3.1 (details r0 group D)'};
        hp = carX.geometry.hpFront; y0 = hp.tie.inner0(2); hp.tie.inner0(2) = sign(y0) * 144.75; carX.geometry.hpFront = hp;
        fprintf('r6.3e: added DLa-DHb (rows now %d); TRI Y %.4f -> %.4f\n', height(M.members), y0, hp.tie.inner0(2));
    end
    F = bfeBuild(M); so = struct('chain', true, 'Sy', 305, 'aero', C.aero, 'cases', LCn, 'rackNode', 'RS', 'rel', C.rel); Q = bfeGussetCredit(mhbStrength(M, r62.I.S, carX, so));
    T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, C.rel)})); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, C.rel(end - 2:end))}));
    gt = Q.gtable; [~, lb_] = ismember(gt.member, Q.table.member); bu = Q.table.buckling(lb_); isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'});
    q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'}); tube = ref.tubeKg + sum(7.85e-6 * F.A(q) .* F.L(q)) - ref.mnh; hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT);
    ue = max(Q.utilEnd, [], 3); H = cell(0, 4); for e = find(any(ue > 1, 2))', j = find(strcmp(gt.member, Q.lab{e}), 1); if isempty(j) || ~isT(j), continue, end, for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(F.X - Q.X(Q.E(e, en), :), 2, 2)); H(end + 1, :) = {Q.lab{e}, F.names{ni}, ue(e, en), gt.status{j}}; end, end, end %#ok<SAGROW>
    u = @(m) gt.utilG(find(strcmp(gt.member, m), 1)); tg = {'r6.3d (reference, re-run)', 'r6.3e (+ DLa-DHb, TRI 144.75)'}; [wm, jw] = max(gt.utilG .* isT);
    fprintf('\n%s: tubes %.3f + gussets %.2f (%d hot) = %.3f kg | K %.1f / %.1f | FAIL %d | worst %.3f (%s) | buckling %.3f | DLa-DLb %.3f | DLa-DHa %.3f | DHa-DHb %.3f\n  hot ends: %s\n', tg{v}, tube, 0.08 * hot, hot, tube + 0.08 * hot, T1.K, T2.K, nf, wm, gt.member{jw}, max(bu(isT)), u('DLa-DLb'), u('DLa-DHa'), u('DHa-DHb'), ...
        strjoin(cellfun(@(a, b, c, d) sprintf('%s@%s %.2f (%s)', a, b, c, d), H(:, 1), H(:, 2), H(:, 3), H(:, 4), 'UniformOutput', false)', '; '));
    if v == 2, j = find(strcmp(gt.member, 'DLa-DHb'), 1); if isempty(j), fprintf('DLa-DHb NOT FOUND in gtable\n'); else, k = find(strcmp(Q.table.member, 'DLa-DHb'), 1); fprintf('DLa-DHb: U_STATIC %.4f (%s) | U_BUCKLING %.4f | Nmax %.0f N | Mmax %.1f N m | hot ends %d status %s | L %d Lb %d\n', gt.utilG(j), Q.table.utilCase{k}, Q.table.buckling(k), Q.table.Nmax_N(k), Q.table.Mmax_Nm(k), gt.hotEnds(j), gt.status{j}, Q.table.L(k), Q.table.Lb(k)); end, end
    res(v).M = M; res(v).Q = Q; res(v).T1 = T1; res(v).T2 = T2; res(v).tube = tube; res(v).hot = hot; res(v).nf = nf; res(v).H = H; res(v).bu = bu; res(v).isT = isT; res(v).F = F; res(v).car = carX;
end
R = res(2); P = struct('FAIL0', R.nf == 0, 'allHotGusseted', isempty(R.H) || all(strcmp(R.H(:, 4), 'gusset')), 'K_ge_r63d', R.T1.K >= C.K - 0.05 && R.T2.K >= C.Kn - 0.05); fprintf('\npass rules r6.3e: %s\n', jsonencode(P));
% member / hot-end tables (both r6.3e)
gt = R.Q.gtable; fid = fopen(fullfile(D3.OUT, 'r6p3e_fe_members.csv'), 'w'); fprintf(fid, 'member,a,b,cls,tube,OD,wall,U_STATIC,U_BUCKLING,hot_ends,status\n');
for e = 1:numel(R.F.lab), j = find(strcmp(gt.member, R.F.lab{e}), 1); if isempty(j), continue, end, fprintf(fid, '%s,%s,%s,%s,%s,%.2f,%.4f,%.4f,%.4f,%d,%s\n', R.F.lab{e}, R.F.names{R.F.E(e, 1)}, R.F.names{R.F.E(e, 2)}, R.F.cls{e}, R.F.tube{e}, R.F.D(e), R.F.t(e), gt.utilG(j), R.bu(j), gt.hotEnds(j), gt.status{j}); end; fclose(fid);
fid = fopen(fullfile(D3.OUT, 'r6p3e_hot_ends.csv'), 'w'); fprintf(fid, 'member,node,end_util\n'); for j = 1:size(R.H, 1), fprintf(fid, '%s,%s,%.3f\n', R.H{j, 1:3}); end; fclose(fid);
% job 2: engine member end forces per case at the bosses (r6.3e FE). Global car axes. Force / moment that the MEMBER applies ON the boss node (= minus the element end force).
Q = R.Q; RR = Q.R; nC = numel(Q.cases); sfac = 1.5 * strcmp(Q.kind, 'ggv') + 1.15 * strcmp(Q.kind, 'design'); bossN = {'EA', 'EB', 'EC', 'ED', 'ELa', 'ELb'};
F2 = bfeBuild(R.M); Xn = Q.X; fid = fopen(fullfile(D3.OUT, 'r6p3e_engine_end_forces.csv'), 'w');
fprintf(fid, '# MR003 r6.3e frame FE (job e057, mhbR63e.m; F05C, true-mass RB cases, pinned front bosses EA / EB (ball + hinge releases), S1 / F1 aero mounts). Car axes X rearward, Y left, Z up. Force (N) and moment (N m) that the member applies ON the boss; raw = unfactored FE, design = raw x factor (1.5 lap-sim ggv, 1.15 design cases). N_axial: member axial force, tension +.\n');
fprintf(fid, 'case_no,case,kind,factor,boss,member,member_role,boss_end,Fx_raw,Fy_raw,Fz_raw,F_raw,Mx_raw,My_raw,Mz_raw,M_raw,N_axial_raw,Fx_design,Fy_design,Fz_design,F_design,M_design,N_axial_design\n');
for b = 1:numel(bossN)
    nb = find(vecnorm(Xn - F2.X(strcmp(F2.names, bossN{b}), :), 2, 2) < 1e-6, 1); if isempty(nb), fprintf('boss %s: node not found\n', bossN{b}); continue, end
    els = find(any(Q.E == nb, 2)); els = els(~contains(Q.lab(els), {'EA-', 'EB-', 'EC-', 'ED-', 'ELa-', 'ELb-'}) | contains(Q.lab(els), 'ENGINE'));   % skip the rigid crankcase stand-in links (boss to boss)
    for e = els(:)'
        if ~RR.alive(e), continue, end
        xa = Q.X(Q.E(e, 1), :); xb = Q.X(Q.E(e, 2), :); L = norm(xb - xa); ex = (xb - xa) / L; rf = [0 0 1]; if abs(ex * rf') > 0.9, rf = [0 1 0]; end; ey = cross(rf, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez];
        en = find(Q.E(e, :) == nb, 1); ix = (en - 1) * 6 + (1:6);
        for c = 1:nC
            fl = RR.elForce(e, :, c); fg = -(lam' * fl(ix(1:3))'); mg = -(lam' * fl(ix(4:6))') / 1000; Nax = fl(7);
            fprintf(fid, '%d,"%s",%s,%.2f,%s,%s,%s,%d,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f\n', c, Q.cases{c}, Q.kind{c}, sfac(c), bossN{b}, Q.lab{e}, Q.role{e}, en, fg, norm(fg), mg, norm(mg), Nax, fg * sfac(c), norm(fg) * sfac(c), norm(mg) * sfac(c), Nax * sfac(c));
        end
    end
end
fclose(fid); fprintf('wrote r6p3e_engine_end_forces.csv\n');
% boss resultant summary (sum over the members at each boss, max over cases, design)
for b = 1:numel(bossN)
    nb = find(vecnorm(Xn - F2.X(strcmp(F2.names, bossN{b}), :), 2, 2) < 1e-6, 1); if isempty(nb), continue, end
    els = find(any(Q.E == nb, 2)); els = els(~contains(Q.lab(els), {'EA-', 'EB-', 'EC-', 'ED-', 'ELa-', 'ELb-'}) | contains(Q.lab(els), 'ENGINE')); fmax = 0; cm = 0;
    for c = 1:nC, fs = [0 0 0]; for e = els(:)', xa = Q.X(Q.E(e, 1), :); xb = Q.X(Q.E(e, 2), :); ex = (xb - xa) / norm(xb - xa); rf = [0 0 1]; if abs(ex * rf') > 0.9, rf = [0 1 0]; end; ey = cross(rf, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez]; en = find(Q.E(e, :) == nb, 1); ix = (en - 1) * 6 + (1:3); fs = fs - (lam' * RR.elForce(e, ix, c)')'; end, if norm(fs) * sfac(c) > fmax, fmax = norm(fs) * sfac(c); cm = c; end, end
    fprintf('boss %-3s members %-40s | max design resultant %.0f N (%s)\n', bossN{b}, strjoin(Q.lab(els)', ' '), fmax, Q.cases{max(cm, 1)});
end
save(fullfile(D3.OUT, 'e057_r63e.mat'), 'res', 'P', '-v7.3');
if all(struct2array(P))
    r63e = C; r63e.name = 'r6.3e (21 Nov 2026: r6.3d + rear-plane diagonal DLa-DHb 25.4 x 1.245 (T 7.3.1) + details r0 steering / engine-tab / FW diff; e055 tabs; rocker r1)'; r63e.Ms = R.M; dm = setdiff(r62.Ms.members.cls, r62.Me.members.cls); Me = R.M; Me.members = Me.members(~ismember(Me.members.cls, dm), :); r63e.Me = Me;
    r63e.R = R.T1; r63e.Rn = R.T2; r63e.K = R.T1.K; r63e.Kn = R.T2.K; r63e.hot = R.hot; r63e.tubeKg = R.tube; r63e.o.Q = R.Q; r63e.o.fail = R.nf; r63e.o.nGusset = R.hot; r63e.o.gusset_kg = 0.08 * R.hot; r63e.o.tube_kg = R.tube; r63e.o.worst = max(gt.utilG(R.isT)); r63e.gq = gt; r63e.car = R.car; r63e.cases = LCn; r63e.source = 'runs/_dev/mhb/mhbR63e.m (job e057)';
    save(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3e_final.mat'), 'r63e'); fprintf('saved r6p3e_final.mat; frame mass %.3f kg (r6.3d %.3f)\n', R.tube + 0.08 * R.hot, C.tubeKg + 0.08 * C.hot);
else, fprintf('r6.3e does NOT pass: r6p3e_final.mat NOT saved\n'); end
