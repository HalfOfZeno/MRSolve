% mhbFinal63b.m (20 Nov 2026, SHADOW runs/_dev/mhb; queue job e021) - FINAL r6.3b frame for issue:
% r6.3b + gusset trade (CL-CU, CL-PB, DHb-PM_ -> B 31.75 x 1.245) + rack stubs (RK_L-RK_R centre span removed; stubs RK-RS / RS_-RK_ to rack clamps at |Y| 60,
% the rack housing RS-RS_ as a pinned axial link) + PL-PU -> C so that the rack load path RS-RK-PU-PL meets the FS T 3.2.1 front bulkhead support minimum (T 2.8.9).
% FE: 14 cases (305 / 1.5 / 1.15, gusset credit, buckling SF 2 K 0.8, inertia relief), front engine bosses pinned (recommended) and rigid (light-study basis); torsion engine in / out.
F6 = struct(); F6.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F6.MH = fullfile(F6.R0, 'runs', '_dev', 'mhb'); F6.F2 = fullfile(F6.R0, 'runs', '_dev', 'frame2'); F6.OD = fullfile(F6.MH, 'final'); if ~isfolder(F6.OD), mkdir(F6.OD); end
addpath(F6.MH, '-begin'); rehash;
F6.L2 = load(fullfile(F6.MH, 'mhb_r6p3b_light2.mat'), 'GT'); F6.A = load(fullfile(F6.MH, 'mhb_r6p3b_light1.mat'), 'ref', 'E0'); ref = F6.A.ref;
r62 = getfield(load(fullfile(F6.F2, 'r6p2_final.mat')), 'r62'); I6 = load(fullfile(F6.F2, 'r6_inputs.mat')); IN = r62.I; carN = r62.car; LC5 = I6.LC5; so0 = struct('chain', true, 'Sy', 305, 'aero', I6.aeroO);
t = splitlines(string(fileread(which('bfeStrength')))); h = find(contains(t, {'rackNode', 'rack'})); for j = h(:)', fprintf('bfeStrength:%d: %s\n', j, extractBefore(strtrim(t(j)) + " ", min(strlength(strtrim(t(j))) + 1, 200))); end
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
M = F6.L2.GT(1).E.M; fprintf('gusset-traded sizes: CL-CU %s, CL-PB %s, DHb-PM_ %s\n', M.members.tube{isPair(M, 'CL', 'CU')}, M.members.tube{isPair(M, 'CL', 'PB')}, M.members.tube{isPair(M, 'DHb', 'PM_')});
M.members.tube(isPair(M, 'PL', 'PU')) = {'C'}; M.members.cls(isPair(M, 'PL', 'PU') | isPair(M, 'PU', 'RK')) = {'FBHS'};
xR = M.allNodes.RK; fprintf('RK node %s\n', mat2str(xR, 7));
M = bfeSplit(M, 'RK', 'RK_', 'RS', [xR(1) 60 xR(3)]); M = bfeSplit(M, 'RS', 'RK_', 'RS_', [xR(1) -60 xR(3)]);
r = isPair(M, 'RK', 'RS') | isPair(M, 'RS_', 'RK_'); M.members.cls(r) = {'FBHS'}; M.members.tube(r) = {'C'}; M.members.note(r) = {'rack stub to the clamp at |Y| 50-70 (centre span removed; cockpit r0)'};
r = isPair(M, 'RS', 'RS_'); M.members.cls(r) = {'plate'}; M.members.tube(r) = {'LNK'}; M.members.note(r) = {'rack housing (Al D38.1 x 3 stand-in: EA as LNK), pinned both ends'};
F = bfeBuild(M); fprintf('elements %d; RS-RS_ present %d\n', size(F.E, 1), any(strcmp(F.lab, 'RS-RS_')));
rel = struct('lab', {}, 'end', {}, 'type', {}, 'axis', {});
for lb = {'M8_-EA', 'ME_-EA', 'M8-EB', 'ME-EB'}, e = find(strcmp(F.lab, lb{1})); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'ball', 'axis', []); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'hinge', 'axis', ax / norm(ax)); end %#ok<SAGROW>
e = find(strcmp(F.lab, 'RS-RS_')); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); relR = struct('lab', {'RS-RS_', 'RS-RS_', 'RS-RS_'}, 'end', {1, 2, 1}, 'type', {'ball', 'ball', 'hinge'}, 'axis', {[], [], ax / norm(ax)});
so = so0; so.cases = LC5; so.rackNode = 'RS';
for v = 1:2
    if v == 1, rv = [rel relR]; tg = 'front bosses PINNED'; else, rv = relR; tg = 'front bosses rigid'; end
    so.rel = rv; Q = bfeGussetCredit(mhbStrength(M, IN.S, carN, so)); T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, rv)}));
    Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); rn = relR; T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, rn)}));
    gt = Q.gtable; [~, lb_] = ismember(gt.member, Q.table.member); bu = Q.table.buckling(lb_); [~, loc] = ismember(gt.member, F.lab(:)); isT = loc > 0; isT(isT) = ~ismember(F.cls(loc(isT)), {'plate', 'engine'}); isT = isT & ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'});
    q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'}); mnh = sum(7.85e-6 * F.A(q) .* F.L(q)); tube = ref.tubeKg + mnh - ref.mnh;
    hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT);
    fprintf('\n=== %s: tubes %.3f kg + gussets %.2f (%d hot ends) = %.3f kg | K %.1f engine in / %.1f out | FAIL %d | worst U_STATIC %.3f, U_BUCKLING %.3f | rack residual %.2g\n', tg, tube, 0.08 * hot, hot, tube + 0.08 * hot, T1.K, T2.K, nf, max(gt.utilG(isT)), max(bu(isT)), Q.residualRel);
    [~, o] = sort(gt.utilG .* isT, 'descend'); fprintf('top: '); for j = o(1:8)', fprintf('%s %.3f; ', gt.member{j}, gt.utilG(j)); end, fprintf('\n');
    for lb = {'RK-RS', 'RS_-RK_', 'PU-RK', 'PU_-RK_', 'PL-PU', 'RS-RS_'}, j = find(strcmp(gt.member, lb{1})); e = find(strcmp(Q.lab, lb{1})); if isempty(e), continue, end
        N = squeeze(Q.R.elForce(e, 7, :)); fprintf('%s: U %.3f, axial %+.0f / %+.0f N (raw), status %s\n', lb{1}, gt.utilG(j(1)), min(N), max(N), gt.status{j(1)}); end
    % hot ends for GUSSET rows: element end with utilEnd > 1
    ue = max(Q.utilEnd, [], 3); H = {}; for e = find(any(ue > 1, 2))', if ~isT(find(strcmp(gt.member, Q.lab{e}), 1)), continue, end, for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(F.X - Q.X(Q.E(e, en), :), 2, 2)); H(end + 1, :) = {Q.lab{e}, F.names{ni}, ue(e, en)}; end, end, end %#ok<SAGROW>
    fprintf('hot ends: '); for j = 1:size(H, 1), fprintf('%s@%s %.2f; ', H{j, :}); end, fprintf('\n');
    R = struct('tag', tg, 'Q', Q, 'K', T1.K, 'Kn', T2.K, 'tube', tube, 'hot', hot, 'gus', 0.08 * hot, 'total', tube + 0.08 * hot, 'nFail', nf, 'H', {H}, 'isT', isT, 'buck', bu); if v == 1, F6.P = R; else, F6.Rg = R; end
end
% member CSV of the issued model (pinned bosses) for the skeleton writer; U values = max of the pinned and the rigid model
P = F6.P; G = F6.Rg; fid = fopen(fullfile(F6.OD, 'r6p3b_final_fe_members.csv'), 'w'); fprintf(fid, 'member,a,b,cls,tube,OD,wall,U_STATIC,U_BUCKLING,U_STATIC_pinned,U_STATIC_rigid,hot_ends,status\n');
for e = 1:numel(F.lab)
    j = find(strcmp(P.Q.gtable.member, F.lab{e}), 1); k = find(strcmp(G.Q.gtable.member, F.lab{e}), 1); if isempty(j), continue, end
    nm = split(F.lab{e}, '-'); fprintf(fid, '%s,%s,%s,%s,%s,%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%s\n', F.lab{e}, F.names{F.E(e, 1)}, F.names{F.E(e, 2)}, F.cls{e}, F.tube{e}, F.D(e), F.t(e), max(P.Q.gtable.utilG(j), G.Q.gtable.utilG(k)), max(P.buck(j), G.buck(k)), P.Q.gtable.utilG(j), G.Q.gtable.utilG(k), P.Q.gtable.hotEnds(j), P.Q.gtable.status{j});
end; fclose(fid);
fid = fopen(fullfile(F6.OD, 'r6p3b_final_hot_ends.csv'), 'w'); fprintf(fid, 'member,node,end_util_pinned\n'); for j = 1:size(P.H, 1), fprintf(fid, '%s,%s,%.3f\n', P.H{j, :}); end
for j = 1:size(G.H, 1), if ~any(strcmp(P.H(:, 1), G.H{j, 1}) & strcmp(P.H(:, 2), G.H{j, 2})), fprintf(fid, '%s,%s,%.3f (rigid model only)\n', G.H{j, :}); end, end; fclose(fid);
fprintf('RS node %s; RS_ %s\n', mat2str(F.X(strcmp(F.names, 'RS'), :), 7), mat2str(F.X(strcmp(F.names, 'RS_'), :), 7));
F6.M = M; save(fullfile(F6.OD, 'r6p3b_final.mat'), 'F6'); copyfile(fullfile(F6.OD, 'r6p3b_final_fe_members.csv'), 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\tabs_r6p3b\r6p3b_final_fe_members.csv'); copyfile(fullfile(F6.OD, 'r6p3b_final_hot_ends.csv'), 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\tabs_r6p3b\r6p3b_final_hot_ends.csv');
