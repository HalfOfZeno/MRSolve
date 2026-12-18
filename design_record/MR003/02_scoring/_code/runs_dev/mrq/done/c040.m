% r6.1 follow-ups from the engine / diff design (19 Nov 2026): (1) carrier posts DLa-DHa, DLb-DHb as real tubes (sized), (2) front engine bosses
% as pins (single bolt on a small face cannot carry the moments the rigid model sends through it): stubs as axial links with tube-B area.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F2 = fullfile(R0, 'runs', '_dev', 'frame2'); cd(R0); addpath(fullfile(R0, 'runs', '_dev', 'frame')); addpath(F2, '-begin');
load(fullfile(F2, 'r6_inputs.mat')); L61 = load(fullfile(F2, 'r6p1_final.mat')); r61 = L61.r61; so = struct('chain', true, 'Sy', 305, 'aero', aeroO);
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
V = {}; M0 = r61.Ms; V(end + 1, :) = {'r6.1 as exported', M0};
M1 = M0; q = isPair(M1, 'DLa', 'DHa') | isPair(M1, 'DLb', 'DHb'); fprintf('carrier post rows found: %d (cls %s, tube %s)\n', nnz(q), strjoin(unique(M1.members.cls(q))', ','), strjoin(unique(M1.members.tube(q))', ','));
M1.members.cls(q) = {'non-primary'}; M1.members.tube(q) = {'N'}; V(end + 1, :) = {'+ carrier posts as real tubes (sized from N)', M1};
M2 = M1; M2.tubes.LNKB = [12.4 6.2]; q2 = isPair(M2, 'M8', 'EB') | isPair(M2, 'M8_', 'EA'); fprintf('front stub rows found: %d (tube %s)\n', nnz(q2), strjoin(unique(M2.members.tube(q2))', ','));
M2.members.tube(q2) = {'LNKB'}; q3 = isPair(M2, 'ME', 'EB') | isPair(M2, 'ME_', 'EA'); fprintf('front strut stand-in rows: %d (cls %s, tube %s)\n', nnz(q3), strjoin(unique(M2.members.cls(q3))', ','), strjoin(unique(M2.members.tube(q3))', ','));
M2.members.tube(q3) = {'LNK'}; V(end + 1, :) = {'+ front bosses pinned (stubs and struts as axial links)', M2};
for k = 1:size(V, 1)
    try
        [Mv, ov] = r6Size2(r61.I, car5, V{k, 2}, LC5, so); Rv = bfeR3Solve(Mv, r61.I.S, struct('clear', false)); Mn = Mv; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Rn = bfeR3Solve(Mn, r61.I.S, struct('clear', false));
        Fv = bfeBuild(Mv); hot = sum(ov.Q.gtable.hotEnds); iq = find(contains(Fv.lab, {'DLa-DHa', 'DLb-DHb', 'M8-EB', 'M8_-EA'}));
        fprintf('%-58s fail %d  tube %.3f kg  gusset ends %d (%.2f kg)  total %.3f  K %.1f (engine out %.1f)  worst %.3f  zero modes %d\n', V{k, 1}, ov.fail, ov.tube_kg, hot, ov.gusset_kg, ov.tube_kg + ov.gusset_kg, Rv.K, Rn.K, ov.worst, Rv.zeroModes);
        fprintf('      '); for j = iq', fprintf('%s %s (%s)  ', Fv.lab{j}, Fv.tube{j}, Fv.cls{j}); end, fprintf('\n');
        gt = ov.Q.gtable; g1 = gt(gt.hotEnds > 0, :); fprintf('      gusset pairs: '); for r = 1:height(g1), fprintf('%s(%d) ', g1.member{r}, g1.hotEnds(r)); end, fprintf('\n');
        res40{k} = struct('name', V{k, 1}, 'Ms', Mv, 'o', ov, 'K', Rv.K, 'Kn', Rn.K); %#ok<SAGROW>
    catch e
        fprintf('%-58s ERROR %s\n', V{k, 1}, getReport(e, 'basic'));
    end
end
save(fullfile(F2, 'r6p1_followups.mat'), 'res40');
