function [v, info] = stationsFromPickups(cF, cR, S, B)
%STATIONSFROMPICKUPS The frame-station variables that a solved corner pair defines (pickups first, 16 Nov 2026).
%   [v, info] = stationsFromPickups(cF, cR, S, B)
%   cF, cR  ranked corners (opt/ranked/hpToCorner) of the solved front / rear corner; S = frameStations at the Step 6
%           pick (its v is the starting point), B = the frame base (frameBaseMR002E)
%   v       S.v with dFH and dMH replaced so that the Front Hoop plane passes through FURAI / FLRAI and the leaned Main
%           Hoop plane through RLFAI (at the base node) / RUFAI
%   info    .frontHoopX .mainHoopBaseX .rearPostX (from the pickups) .postShift_mm (rear-post plane vs S.post.x: no
%           station variable yet - reported) .residual_mm (how far each pickup sits off its derived plane)
v = S.v;
fhX = mean([cF.upper.mr(1), cF.lower.mr(1)]);
lean = S.mh.lean; zb = S.mh.baseZ;
xb = [cR.lower.mf(1) - (cR.lower.mf(3) - zb) * tand(lean), cR.upper.mf(1) - (cR.upper.mf(3) - zb) * tand(lean)];
mhX0 = mean(xb);                                        % MH base X of the leaned plane through both front pickups
postX = mean([cR.upper.mr(1), cR.lower.mr(1)]);
v.dFH = fhX - (B.fh.x + v.dxD);
v.dMH = mhX0 - (B.mh.x + v.dxD);
info = struct('frontHoopX', fhX, 'mainHoopBaseX', mhX0, 'rearPostX', postX, 'postShift_mm', postX - S.post.x, ...
    'residual_mm', struct('FH', abs(cF.upper.mr(1) - cF.lower.mr(1)) / 2, 'MH', abs(diff(xb)) / 2, ...
        'post', abs(cR.upper.mr(1) - cR.lower.mr(1)) / 2));
end
