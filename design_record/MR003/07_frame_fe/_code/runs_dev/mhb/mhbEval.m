function r = mhbEval(M, IN, carN, LC5, so0, resize, ref)
%MHBEVAL Full evaluation of a frame model for the r6.3 light study (20 Nov 2026, SHADOW runs/_dev/mhb): optional r6Size2 (the suite's
% strength sizer: upsizes failing members one stock step per pass), 14-case strength screen with gusset credit, Euler buckling
% (SF 2, K 0.8), torsion test with and without the engine, masses on the r6.2 basis (ref.tubeKg + change of the non-hoop tubes).
if resize, [M, o] = r6Size2(IN, carN, M, LC5, so0); Q = o.Q; else, s = so0; s.cases = LC5; Q = bfeGussetCredit(bfeStrength(M, IN.S, carN, s)); end
F = bfeBuild(M); gt = Q.gtable; [~, loc] = ismember(gt.member, F.lab(:)); isT = loc > 0; isT(isT) = ~ismember(F.cls(loc(isT)), {'plate', 'engine'}); isT = isT & ~ismember(gt.tube, {'LNK', 'LNKB', 'ENG'});
[~, lb] = ismember(gt.member, Q.table.member); buck = Q.table.buckling(lb);
r.M = M; r.Q = Q; r.isT = isT; r.buck = buck; f = strcmp(gt.status, 'FAIL') & isT; r.fail = nnz(f); r.failNames = gt.member(f); r.failU = gt.utilG(f);
r.bfail = nnz(buck > 1 & isT); g = strcmp(gt.status, 'gusset') & isT; r.hot = sum(gt.hotEnds(g)); r.nG = nnz(g);
r.worst = max(gt.utilG(isT)); r.worstB = max(buck(isT)); r.tubes = F.tube(:); r.labs = F.lab(:);
T = mhbTorsion(F); Mn = M; Mn.members = Mn.members(~strcmp(Mn.members.cls, 'engine'), :); Tn = mhbTorsion(bfeBuild(Mn)); r.K = T.K; r.Kn = Tn.K; r.zero = [T.zeroModes Tn.zeroModes];
q = ~ismember(F.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F.tube(:), {'LNK', 'LNKB', 'ENG'}); r.mnh = sum(7.85e-6 * F.A(q) .* F.L(q));
r.tube = ref.tubeKg + r.mnh - ref.mnh; r.gus = 0.08 * r.hot; r.total = r.tube + r.gus; r.ok = Q.ok;
end
