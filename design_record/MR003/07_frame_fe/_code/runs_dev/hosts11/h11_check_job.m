% H11_CHECK_JOB (script; 19 Nov 2026): independent check of F04G / R05B (and of F04F / R05A on the same rows) -> verify.mat
H11 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\hosts11'; addpath(H11, '-begin'); clear H11_HPF H11_HPR
h11_A = load(fullfile(H11, 'F04G_result.mat')); resF = h11_A.h11_res; h11_A = load(fullfile(H11, 'R05B_result.mat')); resR = h11_A.h11_res;
H11_HPF = resF.hp; H11_HPR = resR.hp; VV = struct();
for h11_q = {'front', 'rear'}
    AXLE = h11_q{1}; h11_setup; h11_c0 = h11_car(Lq, S, cs, cc); h11_r = rankedParams(h11_c0, AXLE);
    if strcmp(AXLE, 'front'), h11_new = resF.hp; h11_old = hpF04F; h11_l = {'F04G', 'F04F'}; else, h11_new = resR.hp; h11_old = hpR05A; h11_l = {'R05B', 'R05A'}; end
    h11_cn = hpToCorner(h11_new, h11_r, AXLE); h11_co = hpToCorner(h11_old, h11_r, AXLE);
    VV.(AXLE).new = h11_verify(h11_cn, h11_r, h11_l{1}); VV.(AXLE).old = h11_verify(h11_co, h11_r, h11_l{2});
    [~, h11_gc] = evaluateCornerR(h11_cn, h11_r); VV.(AXLE).cornerGMax = max(h11_gc); VV.(AXLE).cornerNew = h11_cn; VV.(AXLE).cornerOld = h11_co;
    h11_m = {'upper', 'mf'; 'upper', 'mr'; 'upper', 'bj'; 'lower', 'mf'; 'lower', 'mr'; 'lower', 'bj'; 'tie', 'inner'; 'tie', 'outer'; 'wheel', 'center'}; h11_dm = 0;
    for h11_k = 1:size(h11_m, 1), h11_dm = max(h11_dm, norm(h11_cn.(h11_m{h11_k, 1}).(h11_m{h11_k, 2}) - h11_co.(h11_m{h11_k, 1}).(h11_m{h11_k, 2}))); end
    VV.(AXLE).heldPointsMoved = h11_dm; VV.(AXLE).rp = h11_r;
end
save(fullfile(H11, 'verify.mat'), 'VV', 'resF', 'resR', 'hpF04F', 'hpR05A');
for h11_q = {'front', 'rear'}
    for h11_w = {'old', 'new'}
        V = VV.(h11_q{1}).(h11_w{1}); d = V.d; P = V.points;
        fprintf('== %s: feasible %d, %d of %d rows violated, worst %.4g (%s)\n', V.label, V.feasible, V.nViolated, V.nRows, V.gMax, V.worstRow);
        fprintf('  PO %s pivot %s axis %s hs %.1f RP %s RD %s eye %s\n', mat2str(round(P.pushrodOuter, 1)), mat2str(round(P.pivot, 1)), mat2str(round(P.axis, 3)), P.halfSpan, mat2str(round(P.rockerPushrod, 1)), mat2str(round(P.rockerDamper, 1)), mat2str(round(P.damperEye, 1)));
        fprintf('  MR %.3f prog %.3f travel %.1f (droop %.1f bump %.1f) sweep %.1f mu %.1f misalign P %.1f D %.1f plr %.2f (ride %.2f) Fp %.2f Fd %.2f axial %.1f tyre %.1f\n', d.motionRatio, d.progression, d.usableTravel, d.droop, d.bump, d.rockerSweep, d.transmissionAngleMin_deg, d.pushrodOutOfPlane_deg, d.damperOutOfPlane_deg, d.pivotLoadRatio, d.pivotLoadRatioRide, d.pushrodLoadRatio, d.damperLoadRatio, d.rockerAxialOffset, d.tyreClearance);
        fprintf('  host pivot %s: mid %.1f axle %.1f | other %s %.1f || host eye %s: %.1f | other %s %.1f\n', V.hostPivot, V.pivotToHost, V.axleToHost, V.axleOtherName, V.axleToOther, V.hostDamper, V.eyeToHost, V.eyeOtherName, V.eyeToOther);
        fprintf('  rocker: other %s %.1f, tips-host %.1f, lines-host %.1f | damper: other %s %.1f, host %.1f (line %.1f) | pushrod %s %.1f\n', V.rockerOtherName, V.rockerToOther, V.rockerTipToHost, V.rockerAxisLineToHost, V.damperOtherName, V.damperToOther, V.damperToHost, V.damperAxisLineToHost, V.pushrodTubeName, V.pushrodToTube);
        fprintf('  i/e: exh %.1f int %.1f (tightest %s %.1f need %.0f) | clouds %s %.1f | plates %s %.1f | travel %s\n', V.exhClear, V.intClear, V.ieName, V.ieClear, V.ieNeed, V.cloudName, V.cloudClear, V.plateName, V.plateClear, mat2str(V.travelChecked));
        if V.nViolated > 0, [h11_gs, h11_i] = sort(V.gViolated, 'descend'); for h11_k = 1:min(numel(h11_i), 14), fprintf('     %8.3f %s\n', h11_gs(h11_k), V.violated{h11_i(h11_k)}); end, end
    end
    fprintf('  %s corner rows worst %.3g; held points moved %.2g mm\n', h11_q{1}, VV.(h11_q{1}).cornerGMax, VV.(h11_q{1}).heldPointsMoved);
end
