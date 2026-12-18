% rr_seed.m (script; SHADOW runs/_dev/rearact; queue job) - rear actuation re-solve, SEED job: rows at the r6.3e start (pivot pair +24.5) and at R05B, then h11_seed.
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_setup.m');
rr_fid = fopen(fullfile(RA, 'RR1_seed_report.txt'), 'w'); rr_say = @(varargin) [fprintf(varargin{:}), fprintf(rr_fid, varargin{:})];
for rr_k = 1:2
    if rr_k == 1, rr_cx = rr_c; rr_t = 'r6.3e start (ear pair +24.5 mm)'; else, rr_hp5 = H11_HPR; rr_hp5.bellcrank.pivot = rr_hp5.bellcrank.pivot - 24.5 * rr_hp5.bellcrank.axisDir / norm(rr_hp5.bellcrank.axisDir); rr_cx = hpToCorner(rr_hp5, rr_rp, 'rear'); rr_t = 'R05B as issued (r6.3d pivot)'; end
    [rr_d, rr_g, rr_nm] = evaluateActuationR(rr_cx, rr_rp); [~, rr_o] = sort(rr_g, 'descend'); rr_nv = nnz(rr_g > 1e-6);
    rr_say('\n%s: %d of %d rows violated | MR %.3f prog %.3f travel %.1f | ear levers %s (%s / %s) | arms axial %s | transmission %.1f | out of plane rod %.1f damper %.1f\n', rr_t, rr_nv, numel(rr_g), rr_d.motionRatio, rr_d.progression, rr_d.usableTravel, ...
        mat2str(rr_d.earLever, 4), rr_d.earHostTube{1}, rr_d.earHostTube{2}, mat2str(rr_d.armAxial, 4), rr_d.transmissionAngleMin_deg, rr_d.pushrodOutOfPlane_deg, rr_d.damperOutOfPlane_deg);
    for rr_j = rr_o(1:min(10, max(rr_nv, 3)))', rr_say('   %-55s %+.4f\n', rr_nm{rr_j}, rr_g(rr_j)); end
end
fclose(rr_fid);
rr_sd = h11_seed(rr_c, rr_rp, 'rear', H11_HPR, 8, fullfile(RA, 'RR1_seed_report.txt')); rr_hpS = cornerToHp(rr_sd.c, H11_HPR);
[rr_d, rr_g, rr_nm] = evaluateActuationR(rr_sd.c, rr_rp); fprintf('SEED: worst row %.4g, %d violated | MR %.3f prog %.3f travel %.1f | ear levers %s (%s / %s) | arms axial %s | pivot %s axis %s\n', rr_sd.gm, nnz(rr_g > 1e-6), rr_d.motionRatio, rr_d.progression, rr_d.usableTravel, ...
    mat2str(rr_d.earLever, 4), rr_d.earHostTube{1}, rr_d.earHostTube{2}, mat2str(rr_d.armAxial, 4), mat2str((rr_sd.c.rocker.p1 + rr_sd.c.rocker.p2) / 2, 6), mat2str((rr_sd.c.rocker.p2 - rr_sd.c.rocker.p1) / norm(rr_sd.c.rocker.p2 - rr_sd.c.rocker.p1), 4));
save(fullfile(RA, 'RR1_seed.mat'), 'rr_sd', 'rr_hpS'); type(fullfile(RA, 'RR1_seed_report.txt'));
