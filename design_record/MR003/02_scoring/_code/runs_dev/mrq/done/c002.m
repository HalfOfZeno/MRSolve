% engine mount combinations (18 Nov 2026, user: do not use all 6 if 4 is more optimal; 1 front pair + 1 rear pair)
%  A6  all six, chain loop closed in engine + carrier plates (chain false)        = r6 as sized
%  A6c all six, chain pull put through the frame anyway (reference: what the chain load costs)
%  BU  front + rear UPPER: plate links to ELa / ELb removed; chain pull through the frame (single bolt axis = no closed loop)
%  BUp as BU with the single-bolt link DHa-EC / DHb-ED near-pinned (solid 12 mm rod stand-in: no moment at the bolt)
%  CL  front + rear LOWER: plate links to EC / ED removed; chain pull through the frame
%  RR  rear upper + rear lower only (front stubs and their gusset plates removed), chain loop closed
opt0 = struct('Sy', 305, 'aero', aeroO); kgm = struct('A', 1.541, 'B', 0.937, 'C', 0.742, 'N', 0.398);
[Mb, ~] = r6Model2(I5, sel, mounts0); Mb.rackX = I5.hpF.tie.inner0(1); Mb = r6Final(Mb);
rm = @(M, pairs) M.members(~arrayfun(@(r) any(cellfun(@(p) (strcmp(M.members.a{r}, p{1}) && strcmp(M.members.b{r}, p{2})) || (strcmp(M.members.a{r}, p{2}) && strcmp(M.members.b{r}, p{1})), pairs)), (1:height(M.members))'), :);
V = struct('name', {}, 'M', {}, 'chain', {});
V(end + 1) = struct('name', 'A6  all six, chain closed', 'M', Mb, 'chain', false);
V(end + 1) = struct('name', 'A6c all six, chain via frame', 'M', Mb, 'chain', true);
Mu = Mb; Mu.members = rm(Mu, {{'DLa', 'ELa'}, {'DHa', 'ELa'}, {'DLb', 'ELb'}, {'DHb', 'ELb'}}); V(end + 1) = struct('name', 'BU  front + rear upper', 'M', Mu, 'chain', true);
Mp = Mu; Mp.tubes.LNK = [12 6]; q = (strcmp(Mp.members.a, 'DHa') & strcmp(Mp.members.b, 'EC')) | (strcmp(Mp.members.a, 'DHb') & strcmp(Mp.members.b, 'ED')); Mp.members.tube(q) = {'LNK'}; V(end + 1) = struct('name', 'BUp front + rear upper, pinned link', 'M', Mp, 'chain', true);
Ml = Mb; Ml.members = rm(Ml, {{'DHa', 'EC'}, {'DHb', 'ED'}}); V(end + 1) = struct('name', 'CL  front + rear lower', 'M', Ml, 'chain', true);
Mr = Mb; Mr.members = rm(Mr, {{'M8', 'EB'}, {'M8_', 'EA'}, {'ME', 'EB'}, {'ME_', 'EA'}}); V(end + 1) = struct('name', 'RR  rear upper + lower only', 'M', Mr, 'chain', false);
res = cell(numel(V), 1);
for k = 1:numel(V)
    try
        t0 = tic; so = opt0; so.chain = V(k).chain; [Mv, ov, hv] = r6Size2(I5, car5, V(k).M, LC5, so); Rv = bfeR3Solve(Mv, I5.S, struct('clear', false)); K = Rv.K;
        pts = 8.8e-3 * (min(K, 1000) - 749) + 5.3e-3 * max(K - 1000, 0) - 1.27 * (ov.tube_kg + ov.gusset_kg);
        fprintf('%-36s fail %d  K %7.1f  tube %6.3f kg  gussets %4.2f kg (%2d)  worst %.3f  pts %8.3f  chain %5.0f N  zero modes %d  (%.0f s)\n', V(k).name, ov.fail, K, ov.tube_kg, ov.gusset_kg, ov.nGusset, ov.worst, pts, ov.Q.chain_N, Rv.zeroModes, toc(t0));
        res{k} = struct('name', V(k).name, 'Ms', Mv, 'o', ov, 'K', K, 'pts', pts);
        F0 = bfeBuild(V(k).M); F1 = bfeBuild(Mv); ch = find(~strcmp(F0.tube(:), F1.tube(:)) & ~ismember(F1.cls(:), {'plate', 'engine'}));
        for r = ch', fprintf('      %-10s %s -> %s  %4.0f mm\n', F1.lab{r}, F0.tube{r}, F1.tube{r}, F1.L(r)); end
        gt = ov.Q.gtable; g1 = gt(gt.hotEnds > 0, :); fprintf('      gusseted: %s\n', strjoin(g1.member', ', '));
    catch e
        fprintf('%-36s ERROR %s\n', V(k).name, e.message);
    end
end
save(fullfile(F2, 'r6_mount_variants.mat'), 'res');
if isfile(fullfile(h10, 'R06A_solve.txt')), tt = readlines(fullfile(h10, 'R06A_solve.txt')); fprintf('R06A solve file: %d lines, cap 2.8 present %d, done %d\n', numel(tt), any(startsWith(tt, 'cap 2.8')), any(startsWith(tt, 'done'))); end
