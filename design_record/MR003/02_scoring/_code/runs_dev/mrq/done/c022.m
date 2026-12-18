% r6Size2 fixes approved by the user (19 Nov 2026): (1) a gusset is a PAIR of plates per overstressed end (bfeGussetCredit counts 2 per hot
% end): 0.080 kg, not 0.040; (2) a mirrored row whose two sides both fail steps ONE size per pass, not two.
fz = fullfile(F2, 'r6Size2.m'); ts = readlines(fz); copyfile(fz, fullfile(F2, 'r6Size2_before_19nov.m.bak'));
i1 = find(contains(ts, 'ch = false; cen = M.centreNames;'), 1); ts(i1) = replace(ts(i1), 'ch = false; cen = M.centreNames;', 'ch = false; cen = M.centreNames; stepped = false(height(M.members), 1);   % 19 Nov: one size step per row per pass');
i2 = find(contains(ts, 'if isempty(r), continue, end'), 1); ts(i2) = replace(ts(i2), 'if isempty(r), continue, end', 'if isempty(r) || stepped(r), continue, end');
i3 = find(contains(ts, 'M.members.tube{r} = ord{k + 1}; ch = true;'), 1); ts(i3) = replace(ts(i3), 'M.members.tube{r} = ord{k + 1}; ch = true;', 'M.members.tube{r} = ord{k + 1}; ch = true; stepped(r) = true;');
i4 = find(contains(ts, '''gusset_kg'', 0.040 * sum(gt.hotEnds(gus))'), 1); ts(i4) = replace(ts(i4), '''gusset_kg'', 0.040 * sum(gt.hotEnds(gus))', '''gusset_kg'', 0.080 * sum(gt.hotEnds(gus))');
fprintf('patched lines %d %d %d %d\n', i1, i2, i3, i4); writelines(ts, fz); rehash; clear r6Size2
Bm = load(fullfile(F2, 'r6_baseline_for_mass_study.mat')); so = struct('chain', true, 'Sy', 305, 'aero', aeroO);
[M1, o1] = r6Size2(I5, car5, Bm.Mbase, LC5, so); R1 = bfeR3Solve(M1, I5.S, struct('clear', false));
fprintf('r6 baseline, patched sizer: fail %d, tube %.3f kg, gussets %.2f kg (%d ends), total %.3f, K %.1f (was tube 30.398, 25 ends, K 1106.6)\n', o1.fail, o1.tube_kg, o1.gusset_kg, sum(o1.Q.gtable.hotEnds), o1.tube_kg + o1.gusset_kg, R1.K);
[M2, o2] = r6Size2(r61.I, car5, r61.Ms, LC5, so); Fa = bfeBuild(r61.Ms); Fb = bfeBuild(M2);
fprintf('r6.1, patched sizer: fail %d, tube %.3f kg, gussets %.2f kg, total %.3f, tubes changed %d\n', o2.fail, o2.tube_kg, o2.gusset_kg, o2.tube_kg + o2.gusset_kg, nnz(~strcmp(Fa.tube(:), Fb.tube(:))));
