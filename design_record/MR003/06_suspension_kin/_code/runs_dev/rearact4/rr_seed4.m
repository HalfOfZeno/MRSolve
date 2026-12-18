% rr_seed4.m (script; SHADOW runs/_dev/rearact4) - rear PARALLEL-TO-CU-PM rocker concept seed: rr_setup (r6.3e real frame + ear-host rows, RR_EH)
% then rearact4/evaluateActuationR on top (axis parallel to CU-PM, both ears on CU-PM). Starts: RR3 seed, r6.3e corner, and the r6.3e corner with the
% rocker axis re-laid along CU-PM (pivot projected onto the tube, offset r + 28 mm). Writes RR4_seed_report.txt / .mat in runs/_dev/rearact4.
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_setup.m');
R4 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact4';
rr_src = fileread(fullfile(RA, 'evaluateActuationR.m')); rr_src = regexprep(rr_src, 'function \[d, g, rowNames\] = evaluateActuationR\(', 'function [d, g, rowNames] = evaluateActuationR_eh(', 'once');
rr_f = fopen(fullfile(R4, 'evaluateActuationR_eh.m'), 'w'); fwrite(rr_f, rr_src); fclose(rr_f);
addpath(R4, '-begin'); clear evaluateActuationR evaluateActuationR_eh; rehash path;
fprintf('rr_seed4: evaluateActuationR -> %s\n', which('evaluateActuationR'));
rr_log = fullfile(R4, [RR_LABEL '_seed_report.txt']); rr_f = fopen(rr_log, 'w'); fprintf(rr_f, '%s: ear host %s\n', RR_LABEL, jsonencode(rr_rp.earHost)); fclose(rr_f);
RF4 = rr_rp.realFrame; t4 = find(contains(RF4.names(:), 'CU') & contains(RF4.names(:), 'PM'), 1); A4 = RF4.T(t4, 1:3); B4 = RF4.T(t4, 4:6); r4 = RF4.T(t4, 7); w4 = (B4 - A4) / norm(B4 - A4);
fprintf('host tube %s: A %s B %s r %.2f dir %s\n', RF4.names{t4}, mat2str(A4, 6), mat2str(B4, 6), r4, mat2str(w4, 4));
rr_c3 = rr_c; pm4 = (rr_c.rocker.p1 + rr_c.rocker.p2) / 2; v4 = pm4 - A4; s4 = min(max(v4 * w4', 0.55 * norm(B4 - A4)), 0.8 * norm(B4 - A4)); n4 = v4 - (v4 * w4') * w4; n4 = n4 / norm(n4);
hs4 = norm(rr_c.rocker.p2 - rr_c.rocker.p1) / 2; pmN = A4 + s4 * w4 + (r4 + 28) * n4; dP = pmN - pm4;
rr_c3.rocker.p1 = pmN - hs4 * w4; rr_c3.rocker.p2 = pmN + hs4 * w4; rr_c3.rocker.pushrod = rr_c.rocker.pushrod + dP; rr_c3.rocker.damper = rr_c.rocker.damper + dP;
Z3 = load(fullfile(RA, 'RR3_seed.mat')); starts4 = {rr_c3, Z3.rr_sd.c, rr_c};
rr_best = [];
for rr_k = 1:numel(starts4)
    rr_sd = h11_seed(starts4{rr_k}, rr_rp, 'rear', H11_HPR, 6, rr_log);
    if isempty(rr_best) || rr_sd.gm < rr_best.gm, rr_best = rr_sd; end
    if rr_best.gm <= 1e-6, break, end
end
rr_sd = rr_best; rr_hpS = cornerToHp(rr_sd.c, H11_HPR); [rr_d, rr_g, rr_nm] = evaluateActuationR(rr_sd.c, rr_rp);
fprintf('%s SEED: worst row %.4g, %d violated | MR %.3f prog %.3f travel %.1f | ear levers %s (%s / %s) | axis to %s %.2f deg, levers %s | arms axial %s | trans %.1f oop %.1f / %.1f | pivot %s axis %s\n', RR_LABEL, rr_sd.gm, nnz(rr_g > 1e-6), rr_d.motionRatio, rr_d.progression, rr_d.usableTravel, ...
    mat2str(rr_d.earLever, 4), rr_d.earHostTube{1}, rr_d.earHostTube{2}, rr_d.axisTube, rr_d.axisAngle, mat2str(rr_d.axisTubeLever, 4), mat2str(rr_d.armAxial, 4), rr_d.transmissionAngleMin_deg, rr_d.pushrodOutOfPlane_deg, rr_d.damperOutOfPlane_deg, ...
    mat2str((rr_sd.c.rocker.p1 + rr_sd.c.rocker.p2) / 2, 6), mat2str((rr_sd.c.rocker.p2 - rr_sd.c.rocker.p1) / norm(rr_sd.c.rocker.p2 - rr_sd.c.rocker.p1), 4));
fprintf('  rocker points: p1 %s p2 %s pushrod %s damper %s\n', mat2str(rr_sd.c.rocker.p1, 6), mat2str(rr_sd.c.rocker.p2, 6), mat2str(rr_sd.c.rocker.pushrod, 6), mat2str(rr_sd.c.rocker.damper, 6));
try, fprintf('  corner fields: %s\n', strjoin(fieldnames(rr_sd.c)', ' ')); catch, end
[~, rr_o] = sort(rr_g, 'descend'); for rr_j = rr_o(1:15)', fprintf('   %-58s %+.4f\n', rr_nm{rr_j}, rr_g(rr_j)); end
save(fullfile(R4, [RR_LABEL '_seed.mat']), 'rr_sd', 'rr_hpS', 'rr_d', 'rr_g', 'rr_nm');
rmpath(R4); clear evaluateActuationR evaluateActuationR_eh; rehash path;
