% rr_seed2.m (script; SHADOW runs/_dev/rearact) - rear ear-host SEED, variant: needs RR_EH (ear-host overrides) and RR_LABEL; starts from RR1_seed (the minimax point of e068)
% as well as from the r6.3e corner. Writes <RR_LABEL>_seed_report.txt / .mat.
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_setup.m'); rr_Z = load(fullfile(RA, 'RR1_seed.mat'));
rr_log = fullfile(RA, [RR_LABEL '_seed_report.txt']); rr_f = fopen(rr_log, 'w'); fprintf(rr_f, '%s: ear host %s\n', RR_LABEL, jsonencode(cc.actuationExtra.rear.earHost)); fclose(rr_f);
rr_best = []; 
for rr_k = 1:2
    if rr_k == 1, rr_c1 = rr_Z.rr_sd.c; else, rr_c1 = rr_c; end
    rr_sd = h11_seed(rr_c1, rr_rp, 'rear', H11_HPR, 6, rr_log);
    if isempty(rr_best) || rr_sd.gm < rr_best.gm, rr_best = rr_sd; end
    if rr_best.gm <= 1e-6, break, end
end
rr_sd = rr_best; rr_hpS = cornerToHp(rr_sd.c, H11_HPR); [rr_d, rr_g, rr_nm] = evaluateActuationR(rr_sd.c, rr_rp);
fprintf('%s SEED: worst row %.4g, %d violated | MR %.3f prog %.3f travel %.1f | ear levers %s (%s / %s) | arms axial %s | trans %.1f oop %.1f / %.1f | pivot %s axis %s\n', RR_LABEL, rr_sd.gm, nnz(rr_g > 1e-6), rr_d.motionRatio, rr_d.progression, rr_d.usableTravel, ...
    mat2str(rr_d.earLever, 4), rr_d.earHostTube{1}, rr_d.earHostTube{2}, mat2str(rr_d.armAxial, 4), rr_d.transmissionAngleMin_deg, rr_d.pushrodOutOfPlane_deg, rr_d.damperOutOfPlane_deg, ...
    mat2str((rr_sd.c.rocker.p1 + rr_sd.c.rocker.p2) / 2, 6), mat2str((rr_sd.c.rocker.p2 - rr_sd.c.rocker.p1) / norm(rr_sd.c.rocker.p2 - rr_sd.c.rocker.p1), 4));
[~, rr_o] = sort(rr_g, 'descend'); for rr_j = rr_o(1:12)', fprintf('   %-55s %+.4f\n', rr_nm{rr_j}, rr_g(rr_j)); end
save(fullfile(RA, [RR_LABEL '_seed.mat']), 'rr_sd', 'rr_hpS');
