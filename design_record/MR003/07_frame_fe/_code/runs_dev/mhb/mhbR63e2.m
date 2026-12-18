% mhbR63e2.m (21 Nov 2026, SHADOW runs/_dev/mhb; queue job e062) - r6.3e FINAL = r6.3e (e057: + DLa-DHb, TRI 144.75) + lead-approved systems r1 item 7:
% rear rocker ear pair (TAB RBCP, both sides) moved +24.5 mm along the rocker pivot axis (pair centred on the rocker arms). In the suite that is the rear bellcrank
% pivot point (and any bearing-end points) of hpRear translated by +24.5 a; arm points, pushrod and damper points unchanged (same kinematics). FE as mhbR63e.m.
% Re-saves frame2/r6p3e_final.mat and the r6p3e_*.csv tables (they replace the e057 set), and prints the RBCP host-tube utilisations against e057.
D3 = struct(); D3.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(D3.R0); addpath(fullfile(D3.R0, 'runs', '_dev', 'frame'), '-begin'); addpath(fullfile(D3.R0, 'runs', '_dev', 'frame2'), '-begin'); addpath(fullfile(D3.R0, 'runs', '_dev', 'mhb'), '-begin'); rehash path;
D3.OUT = fullfile(D3.R0, 'runs', '_dev', 'mhb', 'final');
E = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3e_final.mat')), 'r63e'); C = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3d_final.mat')), 'r63d');
r62 = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p2_final.mat')), 'r62'); ref = getfield(load(fullfile(D3.R0, 'runs', '_dev', 'mhb', 'mhb_r6p3b_light1.mat'), 'ref'), 'ref');
copyfile(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3e_final.mat'), fullfile(D3.OUT, 'r6p3e_final_e057_before_RBCP_move.mat'), 'f');
hpR = E.car.geometry.hpRear; bc = hpR.bellcrank; fprintf('hpRear.bellcrank fields: %s\n', strjoin(fieldnames(bc)', ', '));
fb = fieldnames(bc); for k = 1:numel(fb), v = bc.(fb{k}); if isnumeric(v) && numel(v) == 3, fprintf('  %-14s %s\n', fb{k}, mat2str(v(:)', 7)); end, end
ax = [0.8699 0.2745 -0.4099]; ax = ax / norm(ax);   % TAB RBCP_L axis (skeleton r6.3d / r6.3e)
if isfield(bc, 'axis') && numel(bc.axis) == 3, a2 = bc.axis(:)' / norm(bc.axis); fprintf('bellcrank.axis %s (skeleton TAB %s, angle %.2f deg)\n', mat2str(a2, 4), mat2str(ax, 4), acosd(min(abs(a2 * ax'), 1))); ax = a2 * sign(a2 * ax'); end
mv = {}; for k = 1:numel(fb), if any(strcmpi(fb{k}, {'pivot', 'pivot0', 'p1', 'p2', 'bearing1', 'bearing2', 'e1', 'e2'})) && isnumeric(bc.(fb{k})) && numel(bc.(fb{k})) == 3, bc.(fb{k}) = bc.(fb{k}) + 24.5 * reshape(ax, size(bc.(fb{k}))); mv{end + 1} = fb{k}; end, end %#ok<SAGROW>
fprintf('moved +24.5 mm along the axis: %s -> pivot now %s\n', strjoin(mv, ', '), mat2str(bc.pivot(:)', 7));
carX = E.car; carX.geometry.hpRear.bellcrank = bc;
M = E.Ms; LCn = E.cases; res = struct(); tg = {'r6.3e (e057, RBCP as r6.3d)', 'r6.3e FINAL (RBCP pair +24.5 mm)'}; cars = {E.car, carX};
hosts = {'PB-PM', 'PB_-PM_', 'CU-PM', 'CU_-PM_', 'PM-DHa', 'DHb-PM_', 'PB-DLa', 'DLb-PB_', 'CL-PB', 'CL_-PB_', 'DLa-DHb'};
for v = 1:2
    F = bfeBuild(M); so = struct('chain', true, 'Sy', 305, 'aero', E.aero, 'cases', LCn, 'rackNode', 'RS', 'rel', E.rel); Q = bfeGussetCredit(mhbStrength(M, r62.I.S, cars{v}, so));
    T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, E.rel)})); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, E.rel(end - 2:end))}));
    gt = Q.gtable; [~, lb_] = ismember(gt.member, Q.table.member); bu = Q.table.buckling(lb_); isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'});
    q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'}); tube = ref.tubeKg + sum(7.85e-6 * F.A(q) .* F.L(q)) - ref.mnh; hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT);
    ue = max(Q.utilEnd, [], 3); H = cell(0, 4); for e = find(any(ue > 1, 2))', j = find(strcmp(gt.member, Q.lab{e}), 1); if isempty(j) || ~isT(j), continue, end, for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(F.X - Q.X(Q.E(e, en), :), 2, 2)); H(end + 1, :) = {Q.lab{e}, F.names{ni}, ue(e, en), gt.status{j}}; end, end, end %#ok<SAGROW>
    u = @(m) gt.utilG(find(strcmp(gt.member, m), 1)); [wm, jw] = max(gt.utilG .* isT);
    fprintf('\n%s: tubes %.3f + gussets %.2f (%d hot) = %.3f kg | K %.1f / %.1f | FAIL %d | worst %.3f (%s) | buckling %.3f\n  hosts: %s\n  hot ends: %s\n', tg{v}, tube, 0.08 * hot, hot, tube + 0.08 * hot, T1.K, T2.K, nf, wm, gt.member{jw}, max(bu(isT)), ...
        strjoin(cellfun(@(m) sprintf('%s %.3f', m, u(m)), hosts, 'UniformOutput', false), ' | '), strjoin(cellfun(@(a, b, c, d) sprintf('%s@%s %.2f (%s)', a, b, c, d), H(:, 1), H(:, 2), H(:, 3), H(:, 4), 'UniformOutput', false)', '; '));
    ln = Q.LC; try, iN = Q.R; catch, end
    res(v).Q = Q; res(v).T1 = T1; res(v).T2 = T2; res(v).tube = tube; res(v).hot = hot; res(v).nf = nf; res(v).H = H; res(v).bu = bu; res(v).isT = isT; res(v).F = F; res(v).car = cars{v};
end
R = res(2); P = struct('FAIL0', R.nf == 0, 'allHotGusseted', isempty(R.H) || all(strcmp(R.H(:, 4), 'gusset')), 'K_ge_r63d', R.T1.K >= C.K - 0.05 && R.T2.K >= C.Kn - 0.05); fprintf('\npass rules r6.3e FINAL: %s\n', jsonencode(P));
gt = R.Q.gtable; fid = fopen(fullfile(D3.OUT, 'r6p3e_fe_members.csv'), 'w'); fprintf(fid, 'member,a,b,cls,tube,OD,wall,U_STATIC,U_BUCKLING,hot_ends,status\n');
for e = 1:numel(R.F.lab), j = find(strcmp(gt.member, R.F.lab{e}), 1); if isempty(j), continue, end, fprintf(fid, '%s,%s,%s,%s,%s,%.2f,%.4f,%.4f,%.4f,%d,%s\n', R.F.lab{e}, R.F.names{R.F.E(e, 1)}, R.F.names{R.F.E(e, 2)}, R.F.cls{e}, R.F.tube{e}, R.F.D(e), R.F.t(e), gt.utilG(j), R.bu(j), gt.hotEnds(j), gt.status{j}); end; fclose(fid);
fid = fopen(fullfile(D3.OUT, 'r6p3e_hot_ends.csv'), 'w'); fprintf(fid, 'member,node,end_util\n'); for j = 1:size(R.H, 1), fprintf(fid, '%s,%s,%.3f\n', R.H{j, 1:3}); end; fclose(fid);
% engine member end forces at the bosses (r6.3e FINAL), same format as e057
Q = R.Q; RR = Q.R; nC = numel(Q.cases); sfac = 1.5 * strcmp(Q.kind, 'ggv') + 1.15 * strcmp(Q.kind, 'design'); bossN = {'EA', 'EB', 'EC', 'ED', 'ELa', 'ELb'}; F2 = R.F; Xn = Q.X;
fid = fopen(fullfile(D3.OUT, 'r6p3e_engine_end_forces.csv'), 'w');
fprintf(fid, '# MR003 r6.3e FINAL frame FE (job e062, mhbR63e2.m: r6.3e + rear rocker ear pair +24.5 mm along the pivot axis; F05C, true-mass RB cases, pinned front bosses EA / EB (ball + hinge releases), S1 / F1 aero mounts). Car axes X rearward, Y left, Z up. Force (N) and moment (N m) that the member applies ON the boss; raw = unfactored FE, design = raw x factor (1.5 lap-sim ggv, 1.15 design cases). N_axial: member axial force, tension +. Rows ENGINE-xx = the engine CG tie (engine inertia / torque reaction) of the FE stand-in; the frame-side load on a boss = the sum of its non-ENGINE rows.\n');
fprintf(fid, 'case_no,case,kind,factor,boss,member,member_role,boss_end,Fx_raw,Fy_raw,Fz_raw,F_raw,Mx_raw,My_raw,Mz_raw,M_raw,N_axial_raw,Fx_design,Fy_design,Fz_design,F_design,M_design,N_axial_design\n');
for b = 1:numel(bossN)
    nb = find(vecnorm(Xn - F2.X(strcmp(F2.names, bossN{b}), :), 2, 2) < 1e-6, 1); if isempty(nb), continue, end
    els = find(any(Q.E == nb, 2)); els = els(~contains(Q.lab(els), {'EA-', 'EB-', 'EC-', 'ED-', 'ELa-', 'ELb-'}) | contains(Q.lab(els), 'ENGINE'));
    for e = els(:)'
        if ~RR.alive(e), continue, end
        xa = Q.X(Q.E(e, 1), :); xb = Q.X(Q.E(e, 2), :); ex = (xb - xa) / norm(xb - xa); rf = [0 0 1]; if abs(ex * rf') > 0.9, rf = [0 1 0]; end; ey = cross(rf, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez];
        en = find(Q.E(e, :) == nb, 1); ix = (en - 1) * 6 + (1:6);
        for c = 1:nC
            fl = RR.elForce(e, :, c); fg = -(lam' * fl(ix(1:3))'); mg = -(lam' * fl(ix(4:6))') / 1000; Nax = fl(7);
            fprintf(fid, '%d,"%s",%s,%.2f,%s,%s,%s,%d,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f\n', c, Q.cases{c}, Q.kind{c}, sfac(c), bossN{b}, Q.lab{e}, Q.role{e}, en, fg, norm(fg), mg, norm(mg), Nax, fg * sfac(c), norm(fg) * sfac(c), norm(mg) * sfac(c), Nax * sfac(c));
        end
    end
end
fclose(fid);
% pickup loads at RBCP (per case, left) before / after: the force is the same, the point moves
for v = 1:2, LN = res(v).Q.LC; end
save(fullfile(D3.OUT, 'e062_r63e_final.mat'), 'res', 'P', 'bc', '-v7.3');
if all(struct2array(P))
    r63e = E; r63e.name = 'r6.3e FINAL (21 Nov 2026: r6.3d + rear-plane diagonal DLa-DHb (T 7.3.1) + details r0 diff; e055 tabs; rocker r1; rear rocker ear pair +24.5 mm along the pivot axis (systems r1 item 7))';
    r63e.R = R.T1; r63e.Rn = R.T2; r63e.K = R.T1.K; r63e.Kn = R.T2.K; r63e.hot = R.hot; r63e.tubeKg = R.tube; r63e.o.Q = R.Q; r63e.o.fail = R.nf; r63e.o.nGusset = R.hot; r63e.o.gusset_kg = 0.08 * R.hot; r63e.o.tube_kg = R.tube; r63e.o.worst = max(gt.utilG(R.isT)); r63e.gq = gt; r63e.car = carX; r63e.source = 'runs/_dev/mhb/mhbR63e2.m (job e062; e057 base)';
    save(fullfile(D3.R0, 'runs', '_dev', 'frame2', 'r6p3e_final.mat'), 'r63e'); fprintf('saved r6p3e_final.mat (FINAL); frame mass %.3f kg\n', R.tube + 0.08 * R.hot);
else, fprintf('r6.3e FINAL does NOT pass: r6p3e_final.mat left as e057\n'); end
d8 = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\r6p3e_transfer';
for f8 = {'r6p3e_fe_members.csv', 'r6p3e_hot_ends.csv', 'r6p3e_engine_end_forces.csv'}, copyfile(fullfile(D3.OUT, f8{1}), fullfile(d8, f8{1}), 'f'); end; fprintf('transfer copies refreshed\n');
