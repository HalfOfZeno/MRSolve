% pr_seed.m (script; SHADOW runs/_dev/pullrod): seed job only. Needs LABEL, PR_HP0, PR_PULL, PR_MU (min transmission angle, deg), PR_NEXTRA.
H11_HPF = PR_HP0; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\pr_setup.m'); cc.actuationExtra.front.minTransmissionAngle_deg = PR_MU; if exist('PR_MIS', 'var') && ~isempty(PR_MIS), cc.actuationExtra.front.rodEndMisalign = PR_MIS; end; if exist('PR_MRLO', 'var') && ~isempty(PR_MRLO), cc.actuationExtra.front.motionRatioAbs = [PR_MRLO 1.3]; end
pr_fid = fopen(fullfile(PR, [LABEL '_seed_report.txt']), 'w'); pr_t0 = tic;
pr_car = h11_car(Lq, S, cs, cc); pr_rp = rankedParams(pr_car, 'front'); pr_c = hpToCorner(PR_HP0, pr_rp, 'front'); fprintf(pr_fid, '%s seed job, min transmission %g deg, out-of-plane limit %g deg, pullrod %d\n', LABEL, pr_rp.minTransmissionAngle_deg, pr_rp.rodEndMisalign, PR_PULL);
pr_cX = pr_c; pr_tag = 'START (hand / previous point)'; pr_metrics;
pr_sd = h11_seed(pr_c, pr_rp, 'front', PR_HP0, PR_NEXTRA, fullfile(PR, [LABEL '_seed.txt'])); pr_hpS = cornerToHp(pr_sd.c, PR_HP0);
fprintf(pr_fid, '\nseed: worst row %.4g (start %d) in %.0f s -> %s\n', pr_sd.gm, pr_sd.start, toc(pr_t0), char(string(pr_sd.gm <= 1e-6) + " feasible"));
pr_cX = pr_sd.c; pr_tag = 'SEED'; pr_metrics; fclose(pr_fid);
save(fullfile(PR, [LABEL '_seed.mat']), 'pr_sd', 'pr_hpS', 'PR_MU', 'PR_PULL'); type(fullfile(PR, [LABEL '_seed_report.txt']));
