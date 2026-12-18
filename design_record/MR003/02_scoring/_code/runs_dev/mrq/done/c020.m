% frame r6.1 = lightest legal candidate of the mass study (user, 19 Nov): CANDN(6) "N-H30 min-mass (no floor X, no RK-F8)"; (5) for comparison
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; F2 = fullfile(R0, 'runs', '_dev', 'frame2'); addpath(fullfile(R0, 'runs', '_dev', 'mass'));
load(fullfile(F2, 'r6_inputs.mat')); G_ = load(fullfile(F2, 'ie_revG_plenum.mat')); Q = load(fullfile(R0, 'runs', '_dev', 'mass', 'mass_results.mat')); B6 = load(fullfile(F2, 'r6_final.mat'));
F6 = bfeBuild(B6.Ms); kgm = @(M, t) 7.85e-6 * pi / 4 * (M.tubes.(t)(1)^2 - (M.tubes.(t)(1) - 2 * M.tubes.(t)(2))^2) * 1000;
for kc = [6 5]
    c = Q.CANDN(kc); Mc = c.r.Ms; Ic = c.I; fprintf('--- %s ---\n', c.name);
    fprintf('tubes: '); f = fieldnames(Mc.tubes); for j = 1:numel(f), fprintf('%s %gx%g (%.3f kg/m)  ', f{j}, Mc.tubes.(f{j}), kgm(Mc, f{j})); end, fprintf('\n');
    fprintf('bulkhead: BB Z %.2f, BT Z %.2f, Y %.2f -> overall %.2f wide x %.2f high (hoop/bulkhead tube OD %g)\n', Mc.allNodes.BB(3), Mc.allNodes.BT(3), Mc.allNodes.BT(2), 2 * Mc.allNodes.BT(2) + 31.75, Mc.allNodes.BT(3) - Mc.allNodes.BB(3) + 31.75, 31.75);
    [Mv, ov] = r6Size2(Ic, car5, Mc, LC5, struct('chain', true, 'Sy', 305, 'aero', aeroO)); Rv = bfeR3Solve(Mv, Ic.S, struct('clear', false));
    Mn = Mv; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Rn = bfeR3Solve(Mn, Ic.S, struct('clear', false));
    Fc = bfeBuild(Mc); Fv = bfeBuild(Mv); hot = sum(ov.Q.gtable.hotEnds);
    fprintf('suite re-check: fail %d, tube %.3f kg, hot ends %d (pairs %.2f kg) -> total %.3f kg; K %.1f (engine out %.1f); views %s; zero modes %d; sizer changed %d tubes; worst %.3f\n', ov.fail, ov.tube_kg, hot, 0.08 * hot, ov.tube_kg + 0.08 * hot, Rv.K, Rn.K, jsonencode(Rv.views), Rv.zeroModes, nnz(~strcmp(Fc.tube(:), Fv.tube(:))), ov.worst);
    ko = ko5; ko.ie(19).P = G_.PG; Rc = bfeR3Solve(Mv, Ic.S, ko); cl = Rc.clear; tu = ~ismember(cl.cls, {'plate', 'engine', 'mount'}); c2 = cl(tu, :);
    fprintf('clearance: engine shortfalls %s | min IE %+.1f (%s) | min rear %+.1f (%s)\n', strjoin(arrayfun(@(i) sprintf('%s %+.1f', c2.member{i}, c2.engineMargin_mm(i)), find(c2.engineMargin_mm < 0)', 'UniformOutput', false), ', '), min(c2.ieMargin_mm), c2.member{find(c2.ieMargin_mm == min(c2.ieMargin_mm), 1)}, min(c2.rearMargin_mm), c2.member{find(c2.rearMargin_mm == min(c2.rearMargin_mm), 1)});
    pk = Rc.pickupTest; fprintf('pickup test fails: %s\n', strjoin(arrayfun(@(i) sprintf('%s@%s', pk.pickup{i}, pk.node{i}), find(~pk.pass)', 'UniformOutput', false), ', '));
    isT = @(F) ~ismember(F.cls(:), {'plate', 'engine'}); gone = setdiff(F6.lab(isT(F6)), Fv.lab(isT(Fv))); new = setdiff(Fv.lab(isT(Fv)), F6.lab(isT(F6)));
    fprintf('removed vs r6: %s\nadded vs r6: %s\n', strjoin(gone', ', '), strjoin(new', ', '));
    [tf, loc] = ismember(Fv.lab, F6.lab); ch = find(tf & isT(Fv)); ch = ch(~strcmp(Fv.tube(ch), F6.tube(loc(ch)))); fprintf('tube changes vs r6: '); for r = ch', fprintf('%s %s>%s, ', Fv.lab{r}, F6.tube{loc(r)}, Fv.tube{r}); end, fprintf('\n');
    gt = ov.Q.gtable; g1 = gt(gt.hotEnds > 0, :); fprintf('gusset pairs: '); for r = 1:height(g1), fprintf('%s(%d) ', g1.member{r}, g1.hotEnds(r)); end, fprintf('\n');
    if kc == 6, r61 = struct('Ms', Mv, 'o', ov, 'R', Rv, 'Rn', Rn, 'Rc', Rc, 'I', Ic, 'name', c.name); end
end
save(fullfile(F2, 'r6p1_final.mat'), 'r61');
