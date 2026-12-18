% rp_seed.m (script; 21 Nov 2026, SHADOW runs/_dev/rearact4) - RP1: REAR PULLROD actuation on r6.3e (lead: "why not along the lower post with a pullrod?").
% Rows = rr_setup (R05B / hosts11 rear rows on the real r6.3e frame + ear-host rows: saddle 10, lever 45, arms centred 18 (raw SF >= 2), forks off,
% usable travel >= 54.2 = 51.2 + 3) + pullrod settings: rod outer on the UPPER wishbone (45 mm inboard of the upper ball joint), rocker / damper hosts on the lower
% r6.3e nodes {PB, DLa, DLb, CL} (pivot) and {PB, DLa, DLb, CL, CU} (damper), a low actuation box X 1300..1850, Y 60..330, Z 60..300 [A], |MR| band 0.89..1.3,
% rod / damper out of plane <= 8 deg. Keep-out rows of R05B (half shafts, diff / carrier, EXH R2 muffler) stay. Two hand starts: (A) damper forward, low and
% longitudinal; (B) damper up the lower post PB-PM. Seed only (h11_seed, 6 extra starts each). Writes rearact4/RP1_seed_report.txt / .mat.
RR_EH = struct('saddle', 10, 'Lmax', 45, 'centre', 18, 'forks', false, 'travelMin', 54.2); RR_LABEL = 'RP1';
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_setup.m'); R4 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact4';
rmpath(R4); clear evaluateActuationR; rehash path; fprintf('rp_seed: evaluateActuationR -> %s\n', which('evaluateActuationR'));
c0 = rr_c; [d0, g0] = evaluateActuationR(c0, rr_rp);
fprintf('R05B (r6.3e): MR %.3f prog %.3f travel %.1f trans %.1f oop %.1f / %.1f | rod load ratio %.2f damper %.2f | rocker centre %s damper mid %s\n', d0.motionRatio, d0.progression, d0.usableTravel, d0.transmissionAngleMin_deg, ...
    d0.pushrodOutOfPlane_deg, d0.damperOutOfPlane_deg, getfield_or(d0, 'pushrodLoadRatio', NaN), getfield_or(d0, 'damperLoadRatio', NaN), mat2str((c0.rocker.p1 + c0.rocker.p2) / 2, 5), mat2str((c0.rocker.damper + c0.damper.chassis) / 2, 5));
cc.actuationExtra.rear.realFrame.hm.hosts = struct('pivot', {{'PB', 'DLa', 'DLb', 'CL'}}, 'damper', {{'PB', 'DLa', 'DLb', 'CL', 'CU'}});
cc.actuationExtra.rear.actuationBox = [1300 1850; 60 330; 60 300]; cc.actuationExtra.rear.rodEndMisalign = 8; cc.actuationExtra.rear.motionRatioAbs = [0.89 1.3];
rp = rankedParams(h11_car(Lq, S, cs, cc), 'rear'); fid = fopen(fullfile(R4, 'RP1_seed_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
say('RP1 rear pullrod: hosts %s | box %s | rows %s\n', jsonencode(rp.realFrame.hm.hosts), mat2str(getfield_or(rp, 'actuationBox', NaN)), jsonencode(rp.earHost));
UBJ = c0.upper.bj; Im = (c0.upper.mf + c0.upper.mr) / 2; PO = UBJ + 45 * (Im - UBJ) / norm(Im - UBJ); RPc = [1700 215 190];
post = [1721.7534 255 348.7971] - [1689.2502 255 159.8185]; post = post / norm(post); DD = {[-1 0 0], post}; tagS = {'(A) damper forward, low, longitudinal', '(B) damper up the lower post PB-PM'};
best = [];
for k = 1:2
    c = c0; r = (PO - RPc) / norm(PO - RPc); dD = DD{k}; u = cross(r, dD); u = u / norm(u); hs = 15.2;
    c.pushrod.outer = PO; c.rocker.p1 = RPc - hs * u; c.rocker.p2 = RPc + hs * u;
    ap = cross(u, r); ap = ap / norm(ap); ad = cross(u, dD); ad = ad / norm(ad); c.rocker.pushrod = RPc + 45 * ap; c.rocker.damper = RPc + 45 * ad; c.damper.chassis = c.rocker.damper + 205 * dD;
    [dS, gS] = evaluateActuationR(c, rp); say('\nstart %s: worst row %.2f, %d violated | MR %.3f trans %.1f\n', tagS{k}, max(gS), nnz(gS > 1e-6), dS.motionRatio, dS.transmissionAngleMin_deg);
    sd = h11_seed(c, rp, 'rear', H11_HPR, 6, fullfile(R4, 'RP1_seed_log.txt')); sd.tag = tagS{k};
    [d, g, nm] = evaluateActuationR(sd.c, rp); [~, o] = sort(g, 'descend');
    uu = sd.c.rocker.p2 - sd.c.rocker.p1; uu = uu / norm(uu);
    say('SEED %s: worst row %.3f, %d violated | MR %.3f prog %.3f travel %.1f | trans %.1f | oop rod %.1f damper %.1f | rod load ratio %.2f (R05B %.2f; opposite sign = tension) | ears %s on %s / %s | arms axial %s\n', ...
        tagS{k}, sd.gm, nnz(g > 1e-6), d.motionRatio, d.progression, d.usableTravel, d.transmissionAngleMin_deg, d.pushrodOutOfPlane_deg, d.damperOutOfPlane_deg, getfield_or(d, 'pushrodLoadRatio', NaN), getfield_or(d0, 'pushrodLoadRatio', NaN), ...
        mat2str(d.earLever, 4), d.earHostTube{1}, d.earHostTube{2}, mat2str(d.armAxial, 4));
    say('  points: rod outer %s | pivot %s axis %s | rocker rod pt %s damper pt %s | damper chassis %s\n', mat2str(sd.c.pushrod.outer, 6), mat2str((sd.c.rocker.p1 + sd.c.rocker.p2) / 2, 6), mat2str(uu, 4), mat2str(sd.c.rocker.pushrod, 6), mat2str(sd.c.rocker.damper, 6), mat2str(sd.c.damper.chassis, 6));
    for j = o(1:min(14, numel(o)))', if g(j) > 1e-6, say('     %-58s %+.3f\n', nm{j}, g(j)); end, end
    % CG: rocker (0.235) + damper (0.394) + half the rod, per side, both sides, vs R05B
    zr = @(cX) [mean([cX.rocker.p1(3) cX.rocker.p2(3)]), mean([cX.rocker.damper(3) cX.damper.chassis(3)]), mean([cX.pushrod.outer(3) cX.rocker.pushrod(3)])];
    dz = zr(sd.c) - zr(c0); dZcar = 2 * (0.235 * dz(1) + 0.394 * dz(2) + 0.5 * 0.549 * dz(3)) / 316.35;
    say('  CG: rocker dZ %+.0f, damper dZ %+.0f, rod dZ %+.0f mm -> car CG Z %+.2f mm (316.35 kg)\n', dz, dZcar);
    sd.d = d; sd.g = g; sd.nm = nm; sd.dZcar = dZcar; if isempty(best) || sd.gm < best.gm, best = sd; end
end
rp_sd = best; save(fullfile(R4, 'RP1_seed.mat'), 'rp_sd', 'c0', 'd0'); fclose(fid);
