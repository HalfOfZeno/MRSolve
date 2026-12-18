% rr5_issue.m (21 Nov 2026, SHADOW runs/_dev/rearact5) - ISSUE of the RR5 rear actuation (lead accepted the e128 polished point as is).
% (1) frame FE on the RR5p points (rr5_fe.m, RR5_FILE = RR5p_seed.mat); (2) hardpoints CSV, car axes (L + R mirror) and the SolidWorks _rh copy (Y_sw = -Y_car);
% (3) per-case rear pickup loads from the FE (Q.info.pickups: raw = unfactored, design = x1.5 ggv / x1.15 design) + rocker loads: pivot = RBCP, damper eye = RDCP,
% pushrod on the rocker = -(RBCP) + RDCP (pickup forces are the forces the suspension applies ON the frame; the rocker is in equilibrium with pushrod, damper and pivot),
% ear split from the load-line offset e (|armCentreOffset|) over the ear span 2 hs: ear near the load line (1 - ... ) = 0.5 + e / (2 hs), far ear = 0.5 - e / (2 hs).
R5 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5'; OD = fullfile(R5, 'issue'); if ~isfolder(OD), mkdir(OD); end
RR5_FILE = 'RR5p_seed.mat'; run(fullfile(R5, 'rr5_fe.m')); clear RR5_FILE;
Zp = load(fullfile(R5, 'RR5p_seed.mat')); c = Zp.rr5_sd.c; d = Zp.rr5_sd.d; u = (c.rocker.p2 - c.rocker.p1) / norm(c.rocker.p2 - c.rocker.p1); pv = (c.rocker.p1 + c.rocker.p2) / 2; hs = norm(c.rocker.p2 - c.rocker.p1) / 2;
P = {'RPRO', 'pushrod outer point on the lower wishbone', c.pushrod.outer; 'RBCP', 'rocker pivot (bearing mid-point)', pv; 'RBE1', 'rocker ear 1 (rear; on PB-PM tab)', c.rocker.p1; ...
     'RBE2', 'rocker ear 2 (front; on the PM bridge plate)', c.rocker.p2; 'RBCPR', 'rocker pushrod point', c.rocker.pushrod; 'RBCDA', 'rocker damper point', c.rocker.damper; 'RDCP', 'damper chassis eye', c.damper.chassis};
hdr = sprintf(['# MR003 rear actuation RR5 (21 Nov 2026), lead-accepted point = queue job e128 (runs/_dev/rearact5/RR5p_seed.mat). Midnight Racing, FS 2027 v1.0.\n' ...
    '# ACCEPTED DEVIATIONS (lead, 21 Nov): usable travel %.2f mm (limit 51.2); rod / damper out of plane %.2f / %.2f deg (limit 8); load line %.2f mm from the bearing mid-point (limit 18); ~0.34 mm short on the remaining active rows (tab windows 23, axle to PB-PM 17.1, pickup clevis 28, rear-ear lever 45, keep-out / ride-length / body clearances).\n' ...
    '# MR %.3f, progression %.3f, min transmission %.1f deg, pivot load ratio %.3f, bearing span %.1f mm (HK1516 pair, raw s0 2.14), axis (unit, ear1 -> ear2) %s.\n'], ...
    d.usableTravel, d.pushrodOutOfPlane_deg, d.damperOutOfPlane_deg, abs(d.armCentreOffset), d.motionRatio, d.progression, d.transmissionAngleMin_deg, d.pivotLoadRatio, 2 * hs, mat2str(u, 5));
for v = 1:2
    if v == 1, fn = 'MR003_rear_actuation_RR5_hardpoints.csv'; ax = '# car axes: X rearward, Y left, Z up, mm; origin front-axle centre on the ground; _L / _R explicit\n'; sg = 1; else, fn = 'MR003_rear_actuation_RR5_hardpoints_rh.csv'; ax = '# SolidWorks copy: Y_sw = -Y_car (the _L points have NEGATIVE Y here)\n'; sg = -1; end
    fid = fopen(fullfile(OD, fn), 'w'); fprintf(fid, '%s', hdr); fprintf(fid, ax); fprintf(fid, 'point,side,description,x,y,z\n');
    for s = [1 -1], for k = 1:size(P, 1), q = P{k, 3} .* [1 s 1]; fprintf(fid, '%s_%s,%s,%s,%.4f,%.4f,%.4f\n', P{k, 1}, char('L' * (s > 0) + 'R' * (s < 0)), char('L' * (s > 0) + 'R' * (s < 0)), P{k, 2}, q(1), sg * q(2), q(3)); end, end
    fprintf(fid, 'AXIS_L,L,rocker axis unit (ear1 -> ear2),%.5f,%.5f,%.5f\nAXIS_R,R,rocker axis unit (ear1 -> ear2),%.5f,%.5f,%.5f\nHALFSPAN,-,bearing half span mm,%.3f,,\n', u(1), sg * u(2), u(3), u(1), -sg * u(2), u(3), hs); fclose(fid);
end
% loads (Q.info.pickups F_N = force MAGNITUDE per pickup and case, N, on the frame)
Q = res(2).Q; T = Q.info.pickups; kinds = Q.kind; nC = numel(Q.cases); sfac = 1.5 * strcmp(kinds, 'ggv') + 1.15 * strcmp(kinds, 'design'); sfac(sfac == 0) = 1; cn = string(T{:, 1}); pk = string(T{:, 2}); F = T{:, 3};
fid = fopen(fullfile(OD, 'MR003_rear_actuation_RR5_pickup_loads.csv'), 'w'); fprintf(fid, '%s# frame FE r6.3e + RR5 (rr5_fe.m on RR5p_seed.mat): force magnitude the suspension applies ON the frame at each rear pickup, N; raw = unfactored, design = raw x factor (1.5 lap-sim ggv, 1.15 design cases)\ncase_no,case,kind,factor,pickup,F_raw,F_design\n', hdr);
for i = 1:height(T), if ~startsWith(pk(i), 'R'), continue, end, ic = find(strcmp(string(Q.cases), cn(i)), 1); fprintf(fid, '%d,"%s",%s,%.2f,%s,%.1f,%.1f\n', ic, cn(i), kinds{ic}, sfac(ic), pk(i), F(i), F(i) * sfac(ic)); end; fclose(fid);
e = abs(d.armCentreOffset); kr = d.pushrodLoadRatio / d.pivotLoadRatio; fid = fopen(fullfile(OD, 'MR003_rear_rocker_RR5_loads.csv'), 'w');
fprintf(fid, '%s# rear rocker (left) per case, N: pivot = |RBCP_L|, damper eye = |RDCP_L| (FE pickups); pushrod = pivot x pushrodLoadRatio / pivotLoadRatio (%.3f / %.3f = %.3f, kinematic ratio at ride); ears = pivot x (0.5 +- e / 2 hs), e %.2f, hs %.2f\ncase_no,case,kind,factor,pivot_raw,damper_raw,pushrod_raw,ear_near_raw,ear_far_raw,pivot_design,damper_design,pushrod_design,ear_near_design\n', hdr, d.pushrodLoadRatio, d.pivotLoadRatio, kr, e, hs);
for ic = 1:nC, iB = find(cn == string(Q.cases{ic}) & pk == "RBCP_L", 1); iD = find(cn == string(Q.cases{ic}) & pk == "RDCP_L", 1); if isempty(iB) || isempty(iD), continue, end, b = F(iB); dm = F(iD); f_ = sfac(ic);
    fprintf(fid, '%d,"%s",%s,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n', ic, Q.cases{ic}, kinds{ic}, f_, b, dm, b * kr, b * (0.5 + e / (2 * hs)), b * (0.5 - e / (2 * hs)), b * f_, dm * f_, b * kr * f_, b * (0.5 + e / (2 * hs)) * f_); end; fclose(fid);
fprintf('RR5 issue written to %s\n', OD); dir(OD)
