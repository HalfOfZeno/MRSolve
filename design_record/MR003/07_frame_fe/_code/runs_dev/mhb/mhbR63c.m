% mhbR63c.m (20 Nov 2026, SHADOW runs/_dev/mhb; queue job e047) - r6.3c = r6.3b + aero mounts r0 (S1 swan neck on PM, F1 arms on BB; PM-PT removed) with the TRACKED (now fixed)
% aeroMountLoads, gusset at PM (PM-DHa / PB-PM) for the new hot end; pass rules; r6p3c_final.mat (struct r63c, fields as r63b) + member / hot-end CSVs for the skeleton writer.
C3 = struct(); C3.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; C3.MH = fullfile(C3.R0, 'runs', '_dev', 'mhb'); C3.F2 = fullfile(C3.R0, 'runs', '_dev', 'frame2'); C3.MF = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_SW_macros\tabs_r6p3b';
w = warning('off', 'MATLAB:rmpath:DirNotFound'); rmpath(fullfile(C3.R0, 'runs', '_dev', 'amr')); warning(w);
addpath(fullfile(C3.R0, 'runs', '_dev', 'frame'), '-begin'); addpath(C3.F2, '-begin'); addpath(C3.MH, '-begin'); rehash path;
t = fileread(which('aeroMountLoads')); fprintf('aeroMountLoads: %s | fixed line present %d | old line present %d\n', which('aeroMountLoads'), contains(t, 'b = [f(1); f(3); myW];'), contains(t, 'b = [f(1); f(3); -myW];'));
L = load(fullfile(C3.MH, 'final', 'r6p3b_final.mat')); F6 = L.F6; r62 = getfield(load(fullfile(C3.F2, 'r6p2_final.mat')), 'r62'); I6 = load(fullfile(C3.F2, 'r6_inputs.mat')); ref = getfield(load(fullfile(C3.MH, 'mhb_r6p3b_light1.mat'), 'ref'), 'ref');
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
M = F6.M; M.members = M.members(~isPair(M, 'PM', 'PT') & ~isPair(M, 'PM_', 'PT_'), :); M.allNodes = rmfield(M.allNodes, intersect(fieldnames(M.allNodes), {'PT', 'PT_'}));
aw = I6.aeroO; aw.c = [-574.6 170.3 1775.1 902.5]; aw.RW = {'PM', [1702 255 401], 'PM', [1742 255 401]}; aw.FW = {'BB', [-573.5 191.1 151.75], 'BB', [-556 191.1 151.75]};
F = bfeBuild(M); rel = struct('lab', {}, 'end', {}, 'type', {}, 'axis', {});
for lb = {'M8_-EA', 'ME_-EA', 'M8-EB', 'ME-EB'}, e = find(strcmp(F.lab, lb{1})); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'ball', 'axis', []); rel(end + 1) = struct('lab', lb{1}, 'end', 2, 'type', 'hinge', 'axis', ax / norm(ax)); end %#ok<SAGROW>
e = find(strcmp(F.lab, 'RS-RS_')); ax = F.X(F.E(e, 2), :) - F.X(F.E(e, 1), :); rel = [rel struct('lab', {'RS-RS_', 'RS-RS_', 'RS-RS_'}, 'end', {1, 2, 1}, 'type', {'ball', 'ball', 'hinge'}, 'axis', {[], [], ax / norm(ax)})];
so = struct('chain', true, 'Sy', 305, 'aero', aw, 'cases', I6.LC5, 'rackNode', 'RS', 'rel', rel); Q = bfeGussetCredit(mhbStrength(M, r62.I.S, r62.car, so));
T1 = mhbTorsion(F, struct('release', {mhbRelease(F.X, F.E, F.lab, rel)})); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Fn = bfeBuild(Mn); T2 = mhbTorsion(Fn, struct('release', {mhbRelease(Fn.X, Fn.E, Fn.lab, rel(end - 2:end))}));
gt = Q.gtable; [~, lb_] = ismember(gt.member, Q.table.member); bu = Q.table.buckling(lb_); isT = ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'}) & ~ismember(Q.role(:), {'engine', 'plate'});
q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'}); mnh = sum(7.85e-6 * F.A(q) .* F.L(q)); tube = ref.tubeKg + mnh - ref.mnh;
hot = sum(gt.hotEnds(strcmp(gt.status, 'gusset') & isT)); nf = nnz(strcmp(gt.status, 'FAIL') & isT);
ue = max(Q.utilEnd, [], 3); H = {}; for e = find(any(ue > 1, 2))', j = find(strcmp(gt.member, Q.lab{e}), 1); if isempty(j) || ~isT(j), continue, end, for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(F.X - Q.X(Q.E(e, en), :), 2, 2)); H(end + 1, :) = {Q.lab{e}, F.names{ni}, ue(e, en), gt.status{j}}; end, end, end %#ok<SAGROW>
ung = H(~strcmp(H(:, 4), 'gusset'), :); u = @(m) gt.utilG(find(strcmp(gt.member, m), 1));
P = struct('FAIL0', nf == 0, 'allHotGusseted', isempty(ung), 'PBPM', max(u('PB-PM'), u('PB_-PM_')) < 0.8, 'CUPM', max(u('CU-PM'), u('CU_-PM_')) < 0.8, 'Kunchanged', abs(T1.K - F6.P.K) < 0.5 && abs(T2.K - F6.P.Kn) < 0.5);
fprintf('r6.3c (S1 + F1, tracked aeroMountLoads): tubes %.3f + gussets %.2f (%d hot ends) = %.3f kg | K %.1f / %.1f (r6.3b %.1f / %.1f) | FAIL %d | worst %.3f buckling %.3f\n', tube, 0.08 * hot, hot, tube + 0.08 * hot, T1.K, T2.K, F6.P.K, F6.P.Kn, nf, max(gt.utilG(isT)), max(bu(isT)));
fprintf('PB-PM %.3f / %.3f, CU-PM %.3f / %.3f, PM-DHa %.3f, DHb-PM_ %.3f\nhot ends: %s\n', u('PB-PM'), u('PB_-PM_'), u('CU-PM'), u('CU_-PM_'), u('PM-DHa'), u('DHb-PM_'), strjoin(cellfun(@(a, b, c) sprintf('%s@%s %.2f', a, b, c), H(:, 1), H(:, 2), H(:, 3), 'UniformOutput', false)', '; '));
fprintf('pass rules: %s -> %s\n', jsonencode(P), char(string(all(struct2array(P)))));
fid = fopen(fullfile(C3.MF, 'r6p3c_fe_members.csv'), 'w'); fprintf(fid, 'member,a,b,cls,tube,OD,wall,U_STATIC,U_BUCKLING,hot_ends,status\n');
for e = 1:numel(F.lab), j = find(strcmp(gt.member, F.lab{e}), 1); if isempty(j), continue, end, fprintf(fid, '%s,%s,%s,%s,%s,%.2f,%.4f,%.4f,%.4f,%d,%s\n', F.lab{e}, F.names{F.E(e, 1)}, F.names{F.E(e, 2)}, F.cls{e}, F.tube{e}, F.D(e), F.t(e), gt.utilG(j), bu(j), gt.hotEnds(j), gt.status{j}); end; fclose(fid);
fid = fopen(fullfile(C3.MF, 'r6p3c_hot_ends.csv'), 'w'); fprintf(fid, 'member,node,end_util\n'); for j = 1:size(H, 1), fprintf(fid, '%s,%s,%.3f\n', H{j, 1:3}); end; fclose(fid);
if all(struct2array(P))
    r63c = getfield(load(fullfile(C3.F2, 'r6p3b_final.mat')), 'r63b'); r63c.name = 'r6.3c (20 Nov 2026: r6.3b + aero mounts r0 S1 + F1, PM-PT removed, gusset PM-DHa / PB-PM)'; r63c.Ms = M; dm = setdiff(r62.Ms.members.cls, r62.Me.members.cls); Me = M; Me.members = Me.members(~ismember(Me.members.cls, dm), :); r63c.Me = Me;
    r63c.R = T1; r63c.Rn = T2; r63c.K = T1.K; r63c.Kn = T2.K; r63c.hot = hot; r63c.tubeKg = tube; r63c.o.Q = Q; r63c.o.fail = nf; r63c.o.nGusset = hot; r63c.o.gusset_kg = 0.08 * hot; r63c.o.tube_kg = tube; r63c.o.worst = max(gt.utilG(isT)); r63c.gq = gt; r63c.rel = rel; r63c.aero = aw; r63c.source = 'runs/_dev/mhb/mhbR63c.m (job e047)';
    save(fullfile(C3.F2, 'r6p3c_final.mat'), 'r63c'); fprintf('saved r6p3c_final.mat; frame mass (tubeKg + 0.08 hot) %.3f kg (r6.3b %.3f, %+.3f)\n', tube + 0.08 * hot, F6.P.tube + F6.P.gus, tube + 0.08 * hot - F6.P.tube - F6.P.gus);
else, fprintf('pass rules not met: r6p3c_final.mat NOT written\n'); end
