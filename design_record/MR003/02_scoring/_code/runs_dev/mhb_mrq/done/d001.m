% d001: r6.3b = r6.2 + FB on the hoop bend + HR-HR_ (C) + rack tubes PU-RK, RK-RK_ at C. Base solve, re-sizing from the class floors, one-by-one removal study.
rehash; IN = r62.I; carN = r62.car; I6 = load(fullfile(F2, 'r6_inputs.mat')); LC5 = I6.LC5; aeroO = I6.aeroO; so0 = struct('chain', true, 'Sy', 305, 'aero', aeroO);
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a));
fb0 = Ms.allNodes.FB; yc = 44.675; zc = 554; Rr = 150; x0 = fb0(1); arcP = @(a) [x0, yc + Rr * cosd(a), zc + Rr * sind(a)]; pFB = [x0 108.068 689.946]; aF = asind((689.946 - zc) / Rr); pHR = [1218.0856 241.1689 916];
M = bfeSplit(Ms, 'F8', 'FB', 'FA', arcP(0)); r = strcmp(M.nodes.name, 'FB'); M.nodes.x(r) = pFB(1); M.nodes.y(r) = pFB(2); M.nodes.z(r) = pFB(3); M.allNodes.FB = pFB;
M = bfeSplit(M, 'FA', 'FB', 'FA1', arcP(aF / 3)); M = bfeSplit(M, 'FA1', 'FB', 'FA2', arcP(2 * aF / 3)); M = bfeSplit(M, 'FB', 'FT', 'FA3', arcP(aF + (90 - aF) / 3)); M = bfeSplit(M, 'FA3', 'FT', 'FA4', arcP(aF + 2 * (90 - aF) / 3));
M = bfeSplit(M, 'M3', 'MB', 'HR', pHR); rw = Ms.members(end, :); rw.a = {'HR'}; rw.b = {'HR_'}; rw.mirror = {'n'}; rw.cls = {'mount'}; rw.tube = {'C'}; rw.note = {'r6.3 head restraint tube'}; M.members = [M.members; rw];
M.members.tube(isPair(M, 'PU', 'RK') | isPair(M, 'RK', 'RK_')) = {'C'}; Mb = M;
F0 = bfeBuild(Ms); q0 = ~ismember(F0.cls(:), {'plate', 'engine', 'hoop'}) & ~ismember(F0.tube(:), {'LNK', 'LNKB', 'ENG'}); ref = struct('tubeKg', r62.tubeKg, 'mnh', sum(7.85e-6 * F0.A(q0) .* F0.L(q0)));
E62 = mhbEval(Ms, IN, carN, LC5, so0, false, ref); fprintf('r6.2 check: tubes %.3f kg, hot ends %d, gussets %.2f, total %.3f, K %.1f / %.1f, worst %.3f / buckling %.3f\n', E62.tube, E62.hot, E62.gus, E62.total, E62.K, E62.Kn, E62.worst, E62.worstB);
E0 = mhbEval(Mb, IN, carN, LC5, so0, false, ref);
fprintf('r6.3b (r6.2 sizes): tubes %.3f kg, hot ends %d on %d members, gussets %.2f kg, total %.3f kg | K %.1f engine in / %.1f out | FAIL %d, buckling > 1: %d | worst U_STATIC %.3f, worst U_BUCKLING %.3f\n', E0.tube, E0.hot, E0.nG, E0.gus, E0.total, E0.K, E0.Kn, E0.fail, E0.bfail, E0.worst, E0.worstB);
Q = E0.Q; ue = max(Q.utilEnd, [], 3); Fq = bfeBuild(Mb); fprintf('   hot ends: '); for e = find(any(ue > 1, 2) & E0.isT)', for en = 1:2, if ue(e, en) > 1, [~, ni] = min(vecnorm(Fq.X - Q.X(Q.E(e, en), :), 2, 2)); fprintf('%s@%s %.3f; ', Q.lab{e}, Fq.names{ni}, ue(e, en)); end, end, end, fprintf('\n');
gt = Q.gtable; T = sortrows(gt(E0.isT, :), 'utilG', 'descend'); fprintf('   top U_STATIC: '); for j = 1:8, fprintf('%s %.3f; ', T.member{j}, T.utilG(j)); end, fprintf('\n');
% ---- re-size from the class floors (suite sizer r6Size2: upsizing by strength only)
cand = {'PL', 'PU'; 'PL', 'F7'; 'CU', 'PM'; 'CL', 'PB'; 'PB', 'PM'; 'PM', 'PT'; 'PB', 'DLa'; 'DLa', 'DLb'; 'DLb', 'PB_'; 'PM', 'DHa'; 'DHa', 'DHb'; 'DHb', 'PM_'; 'BT', 'BX'; 'BX', 'PU_'; 'PL', 'PX'; 'PX', 'F1_'; 'F1', 'F1_'; 'F7', 'HX'; 'HX', 'F1_'};
Mf = Mb; flo = cell(size(cand, 1), 1); fprintf('floors: ');
for k = 1:size(cand, 1), r = find(isPair(Mf, cand{k, 1}, cand{k, 2})); assert(numel(r) == 1); flo{k} = 'N'; if contains(Mf.members.note{r}, 'C floor'), flo{k} = 'C'; end, fprintf('%s-%s %s (now %s); ', cand{k, 1}, cand{k, 2}, flo{k}, Mf.members.tube{r}); Mf.members.tube{r} = flo{k}; end, fprintf('\n');
E1 = mhbEval(Mf, IN, carN, LC5, so0, true, ref);
fprintf('re-sized from the floors: tubes %.3f kg, hot ends %d, gussets %.2f, total %.3f kg (r6.3b %.3f) | K %.1f / %.1f | FAIL %d, buckling > 1: %d | worst %.3f / %.3f\n   size changes against r6.3b: ', E1.tube, E1.hot, E1.gus, E1.total, E0.total, E1.K, E1.Kn, E1.fail, E1.bfail, E1.worst, E1.worstB);
for r = 1:height(Mb.members), if ~strcmp(Mb.members.tube{r}, E1.M.members.tube{r}), fprintf('%s-%s %s->%s; ', Mb.members.a{r}, Mb.members.b{r}, Mb.members.tube{r}, E1.M.members.tube{r}); end, end, fprintf('\n');
cur = E1; if E1.fail > 0 || E1.total > E0.total, cur = E0; fprintf('   (re-sizing is not lighter or fails: r6.3b sizes kept as the start)\n'); end
ord = {'N', 'C', 'B'}; fprintf('step-down polish: ');
for k = 1:size(cand, 1), r = find(isPair(cur.M, cand{k, 1}, cand{k, 2})); i1 = find(strcmp(ord, cur.M.members.tube{r})); i0 = find(strcmp(ord, flo{k})); if isempty(i1) || i1 <= i0, continue, end
    Mt = cur.M; Mt.members.tube{r} = ord{i1 - 1}; try, e = mhbEval(Mt, IN, carN, LC5, so0, false, ref); catch err, fprintf('%s-%s error; ', cand{k, :}); continue, end
    fprintf('%s-%s %s->%s: fail %d, total %+.3f kg, K %+.1f', cand{k, :}, ord{i1}, ord{i1 - 1}, e.fail, e.total - cur.total, e.K - cur.K); if e.fail == 0 && e.bfail == 0 && e.total < cur.total - 1e-6, cur = e; fprintf(' ACCEPTED'); end, fprintf('; '); end, fprintf('\n');
fprintf('min-size r6.3b: tubes %.3f kg, hot ends %d, total %.3f kg, K %.1f / %.1f\n', cur.tube, cur.hot, cur.total, cur.K, cur.Kn); Emin = cur;
% ---- one-by-one removal
grp = {'floor X PL-PX + PX-F1_', {'PL', 'PX'; 'PX', 'F1_'}; 'FH base lateral F1-F1_', {'F1', 'F1_'}; 'FH-plane X F7-HX + HX-F1_', {'F7', 'HX'; 'HX', 'F1_'}; 'top X BT-BX + BX-PU_', {'BT', 'BX'; 'BX', 'PU_'}; 'FLRAI tie PL-F7', {'PL', 'F7'}; 'FUFAI post PL-PU', {'PL', 'PU'}; ...
       'rack rail PU-RK', {'PU', 'RK'}; 'rack lateral RK-RK_', {'RK', 'RK_'}; 'upper cage rail CU-PM', {'CU', 'PM'}; 'lower cage rail CL-PB', {'CL', 'PB'}; 'rear post PB-PM', {'PB', 'PM'}; 'wing post PM-PT', {'PM', 'PT'}; 'diff low PB-DLa', {'PB', 'DLa'}; 'diff low DLa-DLb', {'DLa', 'DLb'}; ...
       'diff low DLb-PB_', {'DLb', 'PB_'}; 'diff high PM-DHa', {'PM', 'DHa'}; 'diff high DHa-DHb', {'DHa', 'DHb'}; 'diff high DHb-PM_', {'DHb', 'PM_'}; 'diff post DLa-DHa', {'DLa', 'DHa'}; 'diff post DLb-DHb', {'DLb', 'DHb'}; 'head restraint HR-HR_', {'HR', 'HR_'}};
resR = cell(size(grp, 1), 1);
for g = 1:size(grp, 1)
    Mx = Emin.M; rr = false(height(Mx.members), 1); for j = 1:size(grp{g, 2}, 1), rr = rr | isPair(Mx, grp{g, 2}{j, 1}, grp{g, 2}{j, 2}); end, Mx.members = Mx.members(~rr, :);
    try
        e = mhbEval(Mx, IN, carN, LC5, so0, false, ref); fprintf('REMOVE %-28s tube %+.3f kg, total %+.3f kg | K %.1f (%+.1f) / %.1f (%+.1f) | zero modes %d/%d | FAIL %d, buckling > 1: %d, hot ends %d (%+d), worst %.3f / %.3f', grp{g, 1}, e.tube - Emin.tube, e.total - Emin.total, e.K, e.K - Emin.K, e.Kn, e.Kn - Emin.Kn, e.zero, e.fail, e.bfail, e.hot, e.hot - Emin.hot, e.worst, e.worstB);
        if e.fail > 0, [~, o] = sort(e.failU, 'descend'); fprintf(' | fails: '); for j = o(1:min(5, end))', fprintf('%s %.2f; ', e.failNames{j}, e.failU(j)); end
            e2 = mhbEval(Mx, IN, carN, LC5, so0, true, ref); fprintf('| after r6Size2: FAIL %d, total %+.3f kg, K %.1f / %.1f, resized: ', e2.fail, e2.total - Emin.total, e2.K, e2.Kn); [tf, loc] = ismember(e2.labs, e.labs); for j = find(tf)', if ~strcmp(e2.tubes{j}, e.tubes{loc(j)}), fprintf('%s %s->%s; ', e2.labs{j}, e.tubes{loc(j)}, e2.tubes{j}); end, end, e.after = e2; end
        fprintf('\n'); resR{g} = e;
    catch err, fprintf('REMOVE %-28s NOT POSSIBLE in the model: %s\n', grp{g, 1}, strtok(err.message, newline)); end
end
save(fullfile(MH, 'mhb_r6p3b_light1.mat'), 'Mb', 'E0', 'E1', 'Emin', 'resR', 'grp', 'cand', 'flo', 'ref');
