% pr_metrics.m (script; SHADOW runs/_dev/pullrod): report block for one front corner pr_cX on the rows of pr_rp; appends to the open file id pr_fid.
% Needs pr_cX, pr_rp, pr_fid, PR_PULL, LABEL, pr_tag.
[pr_dX, pr_gX, pr_rnX] = evaluateActuationR(pr_cX, pr_rp); u = pr_cX.rocker.p2 - pr_cX.rocker.p1; u = u / norm(u); lev = @(p) norm((p - pr_cX.rocker.p1) - ((p - pr_cX.rocker.p1) * u') * u);
[~, o] = sort(pr_gX, 'descend'); nv = nnz(pr_gX > 1e-6); arms = {'lower', 'upper'}; dBJ = norm(pr_cX.pushrod.outer - pr_cX.(arms{PR_PULL + 1}).bj);
Mb = 235 * (abs(pr_dX.pushrodLoadRatio) * dBJ) / (2.32 * 58.5); sb = Mb * 1e3 / 687;   % scaled from the corner CAD agent's F04G result (235 N m at 58.5 mm, rod 2.32 x wheel load), 25.4 x 1.651 leg (Z 687 mm3)
fprintf(pr_fid, '\n%s %s: %d of %d rows violated (worst %.4g: %s)\n', LABEL, pr_tag, nv, numel(pr_gX), pr_gX(o(1)), pr_rnX{o(1)});
for j = o(1:min(12, max(nv, 3)))', fprintf(pr_fid, '   %-50s %+.4f\n', pr_rnX{j}, pr_gX(j)); end
fprintf(pr_fid, '  MR %.3f | progression %.3f | levers rod %.1f / damper %.1f mm (ratio %.2f) | min transmission %.1f deg (tangent %.1f) | out of plane rod %.1f / damper %.1f deg\n', pr_dX.motionRatio, pr_dX.progression, lev(pr_cX.rocker.pushrod), lev(pr_cX.rocker.damper), lev(pr_cX.rocker.damper) / lev(pr_cX.rocker.pushrod), pr_dX.transmissionAngleMin_deg, 90 - pr_dX.transmissionAngleMin_deg, pr_dX.pushrodOutOfPlane_deg, pr_dX.damperOutOfPlane_deg);
fprintf(pr_fid, '  pivot load ratio %.2f (ride %.2f) | rod %+.2f / damper %.2f x wheel load | usable travel %.1f\n', pr_dX.pivotLoadRatio, pr_dX.pivotLoadRatioRide, pr_dX.pushrodLoadRatio, pr_dX.damperLoadRatio, pr_dX.usableTravel);
k = find(contains(pr_rnX, 'keep-out clouds')); fprintf(pr_fid, '  footwell / keep-out clouds + boxes row %+.2f (negative = clear by that much beyond the 25 mm margin)\n', pr_gX(k(1)));
k = find(contains(pr_rnX, 'FUFAI')); if ~isempty(k), [gm, jm] = max(pr_gX(k)); fprintf(pr_fid, '  FUFAI plate rows: worst %+.2f (%s)\n', gm, pr_rnX{k(jm)}); end
fprintf(pr_fid, '  rod point %.1f mm from the %s ball joint; leg bending (scaled from the CAD agent''s F04G 235 N m) %.0f N m -> %.0f MPa on 25.4 x 1.651 | 4130 Fty 517: %.2f at 1.5, %.2f at 1.15 | welded floor 180 (FS T 3.2.4): %.2f unfactored\n', ...
    dBJ, arms{PR_PULL + 1}, Mb, sb, sb * 1.5 / 517, sb * 1.15 / 517, sb / 180);
fprintf(pr_fid, '  points: rod outer %s | p1 %s | p2 %s | rocker rod pt %s | rocker damper pt %s | damper eye %s\n', mat2str(pr_cX.pushrod.outer, 6), mat2str(pr_cX.rocker.p1, 6), mat2str(pr_cX.rocker.p2, 6), mat2str(pr_cX.rocker.pushrod, 6), mat2str(pr_cX.rocker.damper, 6), mat2str(pr_cX.damper.chassis, 6));
