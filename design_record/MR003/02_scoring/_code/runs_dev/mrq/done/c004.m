% engine mount combinations, like for like (18 Nov 2026): every carrier-plate LEG to an engine bolt is a near-pinned link
% (LNK = solid 12 mm steel rod: axial stiffness of a 40 x 8 mm aluminium leg, almost no bending -> a single through-bolt
% carries no moment about its own axis); chain pull through whatever is there (chain true) in every case.
leg = {{'DHa', 'EC'}, {'DLa', 'ELa'}, {'DHa', 'ELa'}, {'DHb', 'ED'}, {'DLb', 'ELb'}, {'DHb', 'ELb'}};
isPair = @(M, p) (strcmp(M.members.a, p{1}) & strcmp(M.members.b, p{2})) | (strcmp(M.members.a, p{2}) & strcmp(M.members.b, p{1}));
Mq = Mb; Mq.tubes.LNK = [12 6]; for k = 1:numel(leg), Mq.members.tube(isPair(Mq, leg{k})) = {'LNK'}; end
drop = @(M, ps) M.members(~any(cell2mat(cellfun(@(p) isPair(M, p), ps, 'UniformOutput', false)), 2), :);
V2 = struct('name', {}, 'M', {}, 'legs_mm', {});
n6 = Mq.allNodes; L = @(a, b) norm(n6.(a) - n6.(b));
V2(end + 1) = struct('name', 'A6p all six', 'M', Mq, 'legs_mm', L('DHa', 'EC') + L('DLa', 'ELa') + L('DHa', 'ELa') + L('DHb', 'ED') + L('DLb', 'ELb') + L('DHb', 'ELb'));
Mx1 = Mq; Mx1.members = drop(Mx1, {{'DLa', 'ELa'}, {'DHa', 'ELa'}, {'DLb', 'ELb'}, {'DHb', 'ELb'}}); V2(end + 1) = struct('name', 'BUp front + rear upper', 'M', Mx1, 'legs_mm', L('DHa', 'EC') + L('DHb', 'ED'));
Mx2 = Mq; Mx2.members = drop(Mx2, {{'DHa', 'EC'}, {'DHb', 'ED'}}); V2(end + 1) = struct('name', 'CLp front + rear lower', 'M', Mx2, 'legs_mm', L('DLa', 'ELa') + L('DHa', 'ELa') + L('DLb', 'ELb') + L('DHb', 'ELb'));
% rear upper with a second leg from the LOW carrier corner (triangulated onto the upper bolt, like the lower option has)
Mx3 = Mx1; Mx3.members = [Mx3.members; cell2table({'DLa', 'EC', 'n', 'plate', 'LNK', 'carrier plate L leg to the upper bolt (stand-in)'; 'DLb', 'ED', 'n', 'plate', 'LNK', 'carrier plate R leg to the upper bolt (stand-in)'}, 'VariableNames', Mx3.members.Properties.VariableNames)];
V2(end + 1) = struct('name', 'BU2 front + rear upper, 2 legs', 'M', Mx3, 'legs_mm', L('DHa', 'EC') + L('DHb', 'ED') + L('DLa', 'EC') + L('DLb', 'ED'));
res2 = cell(numel(V2), 1);
for k = 1:numel(V2)
    try
        so = opt0; so.chain = true; [Mv, ov, hv] = r6Size2(I5, car5, V2(k).M, LC5, so); Rv = bfeR3Solve(Mv, I5.S, struct('clear', false)); K = Rv.K;
        pts = 8.8e-3 * (min(K, 1000) - 749) + 5.3e-3 * max(K - 1000, 0) - 1.27 * (ov.tube_kg + ov.gusset_kg);
        fprintf('%-32s fail %d  K %7.1f  tube %6.3f kg  gussets %4.2f kg (%2d)  worst %.3f  pts %8.3f  plate legs %5.0f mm  zero modes %d\n', V2(k).name, ov.fail, K, ov.tube_kg, ov.gusset_kg, ov.nGusset, ov.worst, pts, V2(k).legs_mm, Rv.zeroModes);
        F0 = bfeBuild(V2(k).M); F1 = bfeBuild(Mv); ch = find(~strcmp(F0.tube(:), F1.tube(:)) & ~ismember(F1.cls(:), {'plate', 'engine'}));
        fprintf('      upsized:'); for r = ch', fprintf(' %s %s->%s,', F1.lab{r}, F0.tube{r}, F1.tube{r}); end, fprintf('\n');
        % axial force in each leg, worst case (for the leg section)
        Q = ov.Q; res2{k} = struct('name', V2(k).name, 'Ms', Mv, 'o', ov, 'K', K, 'pts', pts, 'legs_mm', V2(k).legs_mm);
        gt = ov.Q.gtable; isL = ismember(gt.member, F1.lab(strcmp(F1.tube(:), 'LNK'))); fprintf('      leg utilisation (12 mm rod stand-in, 305 MPa basis): %s\n', strjoin(arrayfun(@(i) sprintf('%s %.2f', gt.member{i}, gt.util(i)), find(isL)', 'UniformOutput', false), ', '));
    catch e
        fprintf('%-32s ERROR %s\n', V2(k).name, getReport(e, 'basic'));
    end
end
save(fullfile(F2, 'r6_mount_variants_pinned.mat'), 'res2');
if isfile(fullfile(h10, 'R06A_solve.txt')), tt = readlines(fullfile(h10, 'R06A_solve.txt')); fprintf('R06A solve file: %d lines, cap 2.8 present %d, done %d\n', numel(tt), any(startsWith(tt, 'cap 2.8')), any(startsWith(tt, 'done'))); end
