% pr_solve.m (script; 20 Nov 2026, SHADOW runs/_dev/pullrod): front actuation-only ranked solve on the issued r6.3b with the pr_setup rows.
% Needs LABEL, PR_HP0 (seed hardpoints, front), PR_PULL (true / false). Solver settings = h11_solve (nStarts 12, ranking_v2c, actuation stages, seed car).
H11_HPF = PR_HP0; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\pr_setup.m');
pr_fid = fopen(fullfile(PR, [LABEL '_solve.txt']), 'w'); pr_t0 = tic;
pr_car = h11_car(Lq, S, cs, cc); pr_rp = rankedParams(pr_car, 'front'); pr_c = hpToCorner(PR_HP0, pr_rp, 'front');
[pr_d, pr_g] = evaluateActuationR(pr_c, pr_rp); fprintf(pr_fid, '%s start: %d rows violated, worst %.2f\n', LABEL, nnz(pr_g > 1e-6), max(pr_g));
pr_sd = h11_seed(pr_c, pr_rp, 'front', PR_HP0, 8, fullfile(PR, [LABEL '_seed.txt'])); fprintf(pr_fid, 'seed: worst row %.4g (start %d) in %.0f s\n', pr_sd.gm, pr_sd.start, toc(pr_t0));
pr_hpS = cornerToHp(pr_sd.c, PR_HP0); cs(strcmp(cs(:, 1), 'geometry.hpFront'), 2) = {pr_hpS};
try
    so = struct('mode', 'optimize', 'layoutRun', LAYOUT_RUN, 'nStarts', 12, 'direct', true, 'axles', {{'front'}}, 'rankedStages', 'actuation', 'seed', 'car', 'cc', cc, ...
        'rankingFile', fullfile(root, 'reports', 'ranking', 'ranking_v2c.mat'), 'carSet', {cs});
    pr_run = runSolveline('MR002G', 'derive', struct('stages', {{'corners'}}, 'stageOpts', struct('corners', so)));
    pr_s = pr_run.stages(strcmp({pr_run.stages.name}, 'corners')); pr_Qo = load(fullfile(root, pr_s.outputsPath)); pr_o = pr_Qo.out;
    fprintf(pr_fid, '%s %s (%.0f s)\n%s\n  solver feasible %g gMax %.3g; report feasible %g gMax %.3g (%d violated)\n', pr_run.runId, pr_run.status, toc(pr_t0), pr_s.gate.message, pr_o.solve.front.feasible, pr_o.solve.front.gMax, pr_o.front.feasible, pr_o.front.gMax, pr_o.front.nViolated);
    pr_res = struct('label', LABEL, 'runId', pr_run.runId, 'hp', pr_o.hp.front, 'solve', pr_o.solve.front, 'report', pr_o.front, 'direct', pr_o.direct, 'seed', pr_sd, 'hpSeed', pr_hpS, 'time_s', toc(pr_t0));
catch pr_e
    fprintf(pr_fid, 'SOLVE ERROR %s\n', getReport(pr_e, 'extended', 'hyperlinks', 'off')); pr_res = struct('label', LABEL, 'hp', pr_hpS, 'seed', pr_sd, 'error', pr_e.message);
end
pr_arms = {'lower', 'upper'};
% metrics of the result on the same rows (re-evaluated) - before / after table input
pr_cR = hpToCorner(pr_res.hp, pr_rp, 'front'); [pr_dR, pr_gR, pr_rn] = evaluateActuationR(pr_cR, pr_rp); u = pr_cR.rocker.p2 - pr_cR.rocker.p1; u = u / norm(u); lev = @(p) norm((p - pr_cR.rocker.p1) - ((p - pr_cR.rocker.p1) * u') * u);
pr_res.d = pr_dR; pr_res.g = pr_gR; pr_res.rows = pr_rn; [~, o] = sort(pr_gR, 'descend');
fprintf(pr_fid, 'RESULT %s: %d rows violated (worst %.3g: %s) | MR %.3f prog %.3f | levers rod %.1f damper %.1f (ratio %.2f) | min transmission %.1f (tangent %.1f) | out of plane rod %.1f damper %.1f | pivot load ratio %.2f (ride %.2f) | rod %.2f damper %.2f per unit wheel load\n', ...
    LABEL, nnz(pr_gR > 1e-6), pr_gR(o(1)), pr_rn{o(1)}, pr_dR.motionRatio, pr_dR.progression, lev(pr_cR.rocker.pushrod), lev(pr_cR.rocker.damper), lev(pr_cR.rocker.damper) / lev(pr_cR.rocker.pushrod), pr_dR.transmissionAngleMin_deg, 90 - pr_dR.transmissionAngleMin_deg, pr_dR.pushrodOutOfPlane_deg, pr_dR.damperOutOfPlane_deg, pr_dR.pivotLoadRatio, pr_dR.pivotLoadRatioRide, pr_dR.pushrodLoadRatio, pr_dR.damperLoadRatio);
for j = o(1:min(8, end))', fprintf(pr_fid, '   %-48s %.3f\n', pr_rn{j}, pr_gR(j)); end
fprintf(pr_fid, 'points: rod outer %s | pivot p1 %s p2 %s | rocker rod pt %s | rocker damper pt %s | damper eye %s\n', mat2str(pr_cR.pushrod.outer, 6), mat2str(pr_cR.rocker.p1, 6), mat2str(pr_cR.rocker.p2, 6), mat2str(pr_cR.rocker.pushrod, 6), mat2str(pr_cR.rocker.damper, 6), mat2str(pr_cR.damper.chassis, 6));
fprintf(pr_fid, 'rod point to its ball joint: %.1f mm; host pivot %s, host damper %s\n', norm(pr_cR.pushrod.outer - pr_cR.(pr_arms{PR_PULL + 1}).bj), jsonencode(getfield_or(pr_dR, 'hostPivot', [])), jsonencode(getfield_or(pr_dR, 'hostDamper', [])));
fclose(pr_fid); save(fullfile(PR, [LABEL '_result.mat']), 'pr_res'); type(fullfile(PR, [LABEL '_solve.txt']));
