function out = h11_seed(c, rp, axle, hpTemplate, nExtra, logFile)
%H11_SEED A feasible start for the F04G / R05B actuation-only solves (19 Nov 2026, hosts11).
%  1. feasSeed (runs/_dev/hosts: min of the worst actuation row, SQP, 30000 evaluations - as R06A_probe_job) from the
%     reference corner;
%  2. if that stops infeasible: h11_feasScaled (the same search with the ratio rows x 100) from the reference corner and
%     from the result of 1;
%  3. if still infeasible: h11_feasScaled from up to nExtra starts drawn uniformly round the best point so far (rng 0;
%     +- 15 % of the variable box, the second half +- 30 %); the first feasible one is kept.
% Nothing else is seeded: the full ranked solve (12 starts, swarms, SQP polish) then starts from this point.
fid = fopen(logFile, 'a'); t0 = tic;
[c1, gm, iS] = feasSeed(c, rp, axle, 'actuation', 30000);
fprintf(fid, '%s feasSeed from the reference corner: worst row %.3f -> %.6f in %.0f s (exit %d, %d rows violated)\n', axle, iS.g0max, gm, toc(t0), iS.exitflag, numel(iS.rowsViolated));
best = struct('c', c1, 'gm', gm, 'start', 0);
if best.gm > 1e-6
    src = {c, c1}; lab = {'the reference corner', 'the feasSeed result'};
    for k = 1:2
        t1 = tic; [ck, gk, ik] = h11_feasScaled(src{k}, rp, 30000);
        fprintf(fid, '  scaled search from %s: worst row %.3f -> %.6f in %.0f s (exit %d, %d rows violated)\n', lab{k}, ik.g0max, gk, toc(t1), ik.exitflag, numel(ik.rowsViolated));
        if gk < best.gm, best = struct('c', ck, 'gm', gk, 'start', -k); end
        if best.gm <= 1e-6, break, end
    end
end
if best.gm > 1e-6 && nExtra > 0
    rng(0); [x0, lb, ub, unpack] = rankedActuationVariables(best.c, rp);
    for k = 1:nExtra
        wd = 0.15 + 0.15 * (k > nExtra / 2); xk = min(max(x0 + (rand(size(x0)) - 0.5) .* (ub - lb) * 2 * wd, lb), ub); t1 = tic;
        try
            [ck, gk, ik] = h11_feasScaled(unpack(xk), rp, 30000);
        catch e
            fprintf(fid, '  start %d ERROR %s\n', k, e.message); continue
        end
        fprintf(fid, '  start %d (+-%.0f %%): worst row %.3f -> %.6f in %.0f s (exit %d, %d rows violated)\n', k, 100 * wd, ik.g0max, gk, toc(t1), ik.exitflag, numel(ik.rowsViolated));
        if gk < best.gm, best = struct('c', ck, 'gm', gk, 'start', k); end
        if best.gm <= 1e-6, break, end
    end
end
[d, g, txt] = h11_show(best.c, rp, sprintf('%s seed (start %d)', axle, best.start), 15); fprintf(fid, '%s', txt);
out = struct('c', best.c, 'gm', best.gm, 'start', best.start, 'd', d, 'g', g, 'hp', cornerToHp(best.c, hpTemplate), 'time_s', toc(t0));
fprintf(fid, '%s seed done: worst row %.6f, %.0f s\n', axle, best.gm, toc(t0)); fclose(fid);
end
