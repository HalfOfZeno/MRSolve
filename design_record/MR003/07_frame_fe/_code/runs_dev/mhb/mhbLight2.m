% mhbLight2.m (20 Nov 2026, SHADOW runs/_dev/mhb; run by queue job e012) - task 4: r6.3b light study, part 2.
% (1) revised load set of /home/claude/loadreview/MR003_load_cases_review_r0.md (cases 1-2 and 5-6 at the speed where v^2 / ay(v) = 30 m, curb as 1.0-to-yield);
% (2) re-size r6.3b under both load sets; (3) gusset trade (hot member one / two stock sizes up, accept when the total falls); (4) subset search of the
% removable groups with r6Size2 re-sizing, mass against K; (5) 180 MPa comparison. Every number is a full mhbEval solve (as d001).
L2 = struct(); L2.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; L2.MH = fullfile(L2.R0, 'runs', '_dev', 'mhb'); L2.F2 = fullfile(L2.R0, 'runs', '_dev', 'frame2'); addpath(L2.MH, '-begin'); rehash;
L2.A = load(fullfile(L2.MH, 'mhb_r6p3b_light1.mat')); L2.r62 = getfield(load(fullfile(L2.F2, 'r6p2_final.mat')), 'r62'); L2.I6 = load(fullfile(L2.F2, 'r6_inputs.mat'));
IN = L2.r62.I; carN = L2.r62.car; LC5 = L2.I6.LC5; so0 = struct('chain', true, 'Sy', 305, 'aero', L2.I6.aeroO); ref = L2.A.ref; Mb = L2.A.Mb; E0 = L2.A.E0;
isPair = @(M, a, b) (strcmp(M.members.a, a) & strcmp(M.members.b, b)) | (strcmp(M.members.a, b) & strcmp(M.members.b, a)); tic;
% ---------------- (1) revised load set
car5 = L2.I6.car5; LCchk = loadCases(car5); fprintf('loadCases(car5) reproduces LC5: max |ay diff| %.3g, max corner diff %.3g N\n', max(abs([LCchk.ay] - [LC5.ay])), max(abs(LCchk(1).corners.RR - LC5(1).corners.RR)));
veh = build_vehicle(carDerive(car5)); Vg = 12:0.25:30; gg = build_ggv(veh, Vg); if isfield(car5, 'structure') && isfield(car5.structure, 'loadFactors'), lf = car5.structure.loadFactors; else, sd = structureDefaults(); lf = sd.loadFactors; end; ay = lf.ggvMargin * gg.ay_max(:)'; Rr = Vg .^ 2 ./ ay; L2.Vstar = interp1(Rr, Vg, 30);
fprintf('ggv: ay at 30 m/s %.2f m/s2 (R %.0f m); v where v^2/ay = 30 m: %.2f m/s, ay there %.2f m/s2\n', ay(end), Rr(end), L2.Vstar, interp1(Vg, ay, L2.Vstar));
LCv = loadCases(car5, struct('veh', veh, 'V', L2.Vstar)); LCr = LC5; LCr(1) = LCv(1); LCr(4) = LCv(4); LCr(1).name = [LC5(1).name ' @' sprintf('%.1f', L2.Vstar) ' m/s']; LCr(4).name = [LC5(4).name ' @' sprintf('%.1f', L2.Vstar) ' m/s'];
cn = fieldnames(LCr(6).corners); for j = 1:numel(cn), LCr(6).corners.(cn{j}) = LCr(6).corners.(cn{j}) / 1.15; end; LCr(6).name = [LC5(6).name ' (abuse, 1.0 to yield)'];
for j = [1 4], fprintf('case %d: V %.1f ax %.2f ay %.2f | RR corner [%s] (was [%s])\n', j, LCr(j).V_mps, LCr(j).ax, LCr(j).ay, num2str(LCr(j).corners.RR, '%.0f '), num2str(LC5(j).corners.RR, '%.0f ')); end
L2.LCr = LCr;
% ---------------- (2) re-size under both sets
ord = {'N', 'C', 'B', 'A'}; cand = L2.A.cand; flo = L2.A.flo;
EVL = @(M, LC, rs) mhbEval(M, IN, carN, LC, so0, rs, ref); prt = @(s, e) fprintf('%-58s tubes %.3f + gussets %.2f (%d hot) = %.3f kg | K %.1f / %.1f | FAIL %d buck %d | worst %.3f / %.3f\n', s, e.tube, e.gus, e.hot, e.total, e.K, e.Kn, e.fail, e.bfail, e.worst, e.worstB);
prt('current loads, r6.3b', E0); Er0 = EVL(Mb, LCr, false); prt('REVISED loads, r6.3b sizes', Er0);
Mf = Mb; for k = 1:size(cand, 1), Mf.members.tube{isPair(Mf, cand{k, 1}, cand{k, 2})} = flo{k}; end
Er1 = EVL(Mf, LCr, true); prt('REVISED loads, re-sized from the class floors (r6Size2)', Er1);
cur = Er0; if Er1.fail == 0 && Er1.total < Er0.total, cur = Er1; end
for k = 1:size(cand, 1), r = find(isPair(cur.M, cand{k, 1}, cand{k, 2})); i1 = find(strcmp(ord, cur.M.members.tube{r})); i0 = find(strcmp(ord, flo{k})); if isempty(i1) || i1 <= i0, continue, end
    Mt = cur.M; Mt.members.tube{r} = ord{i1 - 1}; e = EVL(Mt, LCr, false); if e.fail == 0 && e.bfail == 0 && e.total < cur.total - 1e-6, cur = e; fprintf('  revised step-down accepted: %s-%s %s->%s (%+.3f kg)\n', cand{k, :}, ord{i1}, ord{i1 - 1}, e.total - cur.total); end, end
L2.Erev = cur; prt('REVISED loads, lightest found (re-size + step-down)', cur);
fprintf('  size changes against r6.3b: '); for r = 1:height(Mb.members), if ~strcmp(Mb.members.tube{r}, cur.M.members.tube{r}), fprintf('%s-%s %s->%s; ', Mb.members.a{r}, Mb.members.b{r}, Mb.members.tube{r}, cur.M.members.tube{r}); end, end, fprintf('\n');
% ---------------- (3) gusset trade (both load sets)
fix = {'PU', 'RK'; 'RK', 'RK_'; 'DLa', 'DHa'; 'DLb', 'DHb'; 'HR', 'HR_'}; GT = struct();
for ls = 1:2
    if ls == 1, LCu = LC5; cur = E0; else, LCu = LCr; cur = L2.Erev; end; log = {};
    for pass = 1:3, gain = false; gt = cur.Q.gtable;
        for r = 1:height(cur.M.members)
            mm = cur.M.members(r, :); if ismember(mm.cls{1}, {'hoop', 'engine', 'plate'}) || ismember(mm.tube{1}, {'ENG', 'LNK', 'LNKB', 'H', 'PLT'}), continue, end
            fx = false(height(cur.M.members), 1); for j = 1:size(fix, 1), fx = fx | isPair(cur.M, fix{j, 1}, fix{j, 2}); end, if fx(r), continue, end
            lb = {[mm.a{1} '-' mm.b{1}], [mm.b{1} '-' mm.a{1}], [mm.a{1} '_-' mm.b{1} '_'], [mm.b{1} '_-' mm.a{1} '_']}; g = ismember(gt.member, lb); if ~any(g) || sum(gt.hotEnds(g)) == 0, continue, end
            i1 = find(strcmp(ord, mm.tube{1})); best = [];
            for i2 = i1 + 1:numel(ord), Mt = cur.M; Mt.members.tube{r} = ord{i2}; e = EVL(Mt, LCu, false); if e.fail == 0 && e.bfail == 0 && e.total < cur.total - 1e-4 && (isempty(best) || e.total < best.total), best = e; bs = ord{i2}; end, end
            if ~isempty(best), log{end + 1} = sprintf('%s-%s %s->%s: %+.3f kg, K %+.1f, hot %d->%d', mm.a{1}, mm.b{1}, mm.tube{1}, bs, best.total - cur.total, best.K - cur.K, cur.hot, best.hot); cur = best; gain = true; gt = cur.Q.gtable; fprintf('  [%d] gusset trade accepted %s\n', ls, log{end}); end %#ok<SAGROW>
        end
        if ~gain, break, end
    end
    GT(ls).E = cur; GT(ls).log = log; prt(sprintf('[%d] after the gusset trade', ls), cur);
end
L2.GT = GT; fprintf('time so far %.0f s\n', toc); save(fullfile(L2.MH, 'mhb_r6p3b_light2.mat'), 'L2', 'GT');
% ---------------- (4) subset search from the gusset-traded r6.3b (current loads), each subset re-sized with r6Size2
grp = {'PL-F7', {'PL', 'F7'}; 'RK-RK_', {'RK', 'RK_'}; 'F1-F1_', {'F1', 'F1_'}; 'FH X', {'F7', 'HX'; 'HX', 'F1_'}; 'DHa-DHb', {'DHa', 'DHb'}}; ng = size(grp, 1); SS = struct('set', {}, 'total', {}, 'K', {}, 'Kn', {}, 'fail', {}, 'note', {});
for ls = 1:2
    if ls == 1, LCu = LC5; else, LCu = LCr; end; E = GT(ls).E;
    for mask = 0:2 ^ ng - 1
        Mx = E.M; rr = false(height(Mx.members), 1); nm = {};
        for gi = 1:ng, if bitget(mask, gi), nm{end + 1} = grp{gi, 1}; for j = 1:size(grp{gi, 2}, 1), rr = rr | isPair(Mx, grp{gi, 2}{j, 1}, grp{gi, 2}{j, 2}); end, end, end %#ok<SAGROW>
        Mx.members = Mx.members(~rr, :); s = strjoin(nm, '+'); if isempty(s), s = '(none)'; end
        try, e = EVL(Mx, LCu, mask > 0); SS(end + 1) = struct('set', sprintf('[%d] %s', ls, s), 'total', e.total, 'K', e.K, 'Kn', e.Kn, 'fail', e.fail + e.bfail, 'note', ''); %#ok<SAGROW>
        catch err, SS(end + 1) = struct('set', sprintf('[%d] %s', ls, s), 'total', NaN, 'K', NaN, 'Kn', NaN, 'fail', -1, 'note', strtok(err.message, newline)); end %#ok<SAGROW>
        fprintf('  SUBSET %-40s total %.3f kg | K %.1f / %.1f | fail %d %s\n', SS(end).set, SS(end).total, SS(end).K, SS(end).Kn, SS(end).fail, SS(end).note);
    end
    q = arrayfun(@(x) startsWith(x.set, sprintf('[%d]', ls)) && x.fail == 0, SS); T = SS(q);
    for Kf = [749 777 850 900], ok = [T.K] >= Kf; if any(ok), [~, i] = min([T(ok).total]); TT = T(ok); fprintf('[%d] lightest with K >= %d: %s, %.3f kg, K %.1f\n', ls, Kf, TT(i).set, TT(i).total, TT(i).K); end, end
end
L2.SS = SS; fprintf('time %.0f s\n', toc); save(fullfile(L2.MH, 'mhb_r6p3b_light2.mat'), 'L2', 'GT', 'SS');
% ---------------- (5) 180 MPa comparison (welded yield everywhere), current loads, r6Size2 from r6.3b
so180 = so0; so180.Sy = 180; e = mhbEval(Mb, IN, carN, LC5, so180, true, ref); prt('180 MPa everywhere, r6.3b re-sized by r6Size2 (current loads)', e); L2.E180 = e;
e = mhbEval(Mb, IN, carN, LCr, so180, true, ref); prt('180 MPa everywhere, r6.3b re-sized by r6Size2 (REVISED loads)', e); L2.E180r = e;
save(fullfile(L2.MH, 'mhb_r6p3b_light2.mat'), 'L2', 'GT', 'SS'); fprintf('total time %.0f s\n', toc);
