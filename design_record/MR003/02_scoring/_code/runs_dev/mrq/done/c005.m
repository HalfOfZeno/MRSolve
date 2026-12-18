% frame r6 final = A6p (all six bosses, carrier legs as near-pinned links, chain pull applied): numbers + skeleton export
r6 = res2{1}; Ms = r6.Ms; o = r6.o; M = Mq;
Rk = bfeR3Solve(Ms, I5.S, struct('clear', false)); Mn = Ms; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Rn = bfeR3Solve(Mn, I5.S, struct('clear', false));
Mt = Ms; Mt.members = Mt.members(~ismember(Mt.members.cls, {'engine', 'plate'}), :); Rt = bfeR3Solve(Mt, I5.S, struct('clear', false));
fprintf('r6 final: K %.1f (engine out %.1f, tubes only %.1f); tube %.3f kg; gussets %.2f kg, %d members, %d hot ends; worst %.3f; views %s\n', Rk.K, Rn.K, Rt.K, o.tube_kg, o.gusset_kg, o.nGusset, sum(o.Q.gtable.hotEnds), o.worst, jsonencode(Rk.views));
gt = o.Q.gtable; g1 = sortrows(gt(gt.hotEnds > 0, :), 'util', 'descend'); for r = 1:height(g1), fprintf('   gusset %-10s %-3s util %.2f -> %.2f, hot ends %d\n', g1.member{r}, g1.tube{r}, g1.util(r), g1.utilG(r), g1.hotEnds(r)); end
ko = ko5; ko.ie(19).P = G_.PG; Rc = bfeR3Solve(Ms, I5.S, ko); cl = Rc.clear; tu = ~ismember(cl.cls, {'plate', 'engine', 'mount'}); c2 = cl(tu, :);
fprintf('clearance minima (tubes, stubs excluded): engine %+.1f (%s), IE %+.1f (%s vs %s), rear %+.1f (%s vs %s)\n', min(c2.engineMargin_mm), c2.member{find(c2.engineMargin_mm == min(c2.engineMargin_mm), 1)}, min(c2.ieMargin_mm), c2.member{find(c2.ieMargin_mm == min(c2.ieMargin_mm), 1)}, string(c2.ieCapsule(find(c2.ieMargin_mm == min(c2.ieMargin_mm), 1))), min(c2.rearMargin_mm), c2.member{find(c2.rearMargin_mm == min(c2.rearMargin_mm), 1)}, string(c2.rearObject(find(c2.rearMargin_mm == min(c2.rearMargin_mm), 1))));
fprintf('engine-margin shortfalls: %s\n', strjoin(arrayfun(@(i) sprintf('%s %+.1f', c2.member{i}, c2.engineMargin_mm(i)), find(c2.engineMargin_mm < 0)', 'UniformOutput', false), ', '));
Mx = Ms; Mx.members = Mx.members(~ismember(Mx.members.cls, {'plate', 'engine'}), :); Fx = bfeBuild(Mx); inx = ismember(gt.member, Fx.lab);
SR = struct('static', struct('member', {gt.member(inx)}, 'util', gt.utilG(inx)), 'fatigue', struct('member', {gt.member(inx & gt.hotEnds > 0)}, 'D', ones(nnz(inx & gt.hotEnds > 0), 1)));
meta = struct('frame', 'r6', 'set', 'PTCU+F1x + rack lateral RK + rear side-frame C floor', ...
    'criterion', '305 MPa (FS T 3.2.4 fixes the SES property set; 305 = non-welded yield) /1.5 recurring /1.15 rare; welded ends by gusset credit', ...
    'corners', 'F04F + R05A', 'K_Nm_per_deg', sprintf('%.0f with the engine at 6 bosses; %.0f engine out', Rk.K, Rn.K), 'tube_kg', sprintf('%.2f', o.tube_kg), 'gusset_kg', sprintf('%.2f', o.gusset_kg), ...
    'engine_bosses', 'EA EB front (stubs from M8 + gusset plates to ME); EC ED rear upper and ELa ELb rear lower on the diff carrier plates', ...
    'plates_not_tubes', 'carrier L: DLa-DHa-EC-ELa; carrier R: DLb-DHb-ED-ELb; front boss gussets ME-EB and ME_-EA', ...
    'engine_boss_points', sprintf('EA %s; EB %s; EC %s; ED %s; ELa %s; ELb %s', mat2str(round(Ms.allNodes.EA, 1)), mat2str(round(Ms.allNodes.EB, 1)), mat2str(round(Ms.allNodes.EC, 1)), mat2str(round(Ms.allNodes.ED, 1)), mat2str(round(Ms.allNodes.ELa, 1)), mat2str(round(Ms.allNodes.ELb, 1))), ...
    'wing_loads', 'FW 1670 N on BT/BB; RW 1229 N on PT/PM (rev A peak)', 'chain_pull_N', sprintf('%.0f', o.Q.chain_N));
fcsv = fullfile(F2, 'MR003_frame_r6_skeleton.csv'); ox = bfeExportSkeleton(Fx, I5.S, car5, fcsv, struct('SR', SR, 'meta', meta)); disp(ox);
copyfile(fcsv, 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_frame_r6_skeleton.csv');
save(fullfile(F2, 'r6_final.mat'), 'Ms', 'o', 'M', 'Rk', 'Rn', 'Rt', 'Rc', 'sel');
isT = ~ismember(Fx.cls(:), {'plate', 'engine'}); mk = 7.85e-6 * Fx.A(:) .* Fx.L(:); tb = {'A', 'B', 'C', 'N'}; for k = 1:4, q = strcmp(Fx.tube(:), tb{k}); fprintf('  %s: %2d members %6.2f m %6.3f kg\n', tb{k}, nnz(q), sum(Fx.L(q)) / 1000, sum(mk(q))); end
pk = Rc.pickupTest; fprintf('pickup test fails: %s\n', strjoin(arrayfun(@(i) sprintf('%s@%s %.0f deg', pk.pickup{i}, pk.node{i}, pk.planAngleMax(i)), find(~pk.pass)', 'UniformOutput', false), ', '));
if isfile(fullfile(h10, 'R06A_solve.txt')), tt = readlines(fullfile(h10, 'R06A_solve.txt')); fprintf('R06A solve file: %d lines, cap 2.8 present %d, done %d\n', numel(tt), any(startsWith(tt, 'cap 2.8')), any(startsWith(tt, 'done'))); end
