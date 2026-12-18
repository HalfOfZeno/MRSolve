% rr5_seed.m (script; 21 Nov 2026, SHADOW runs/_dev/rearact5) - RR5 rear rocker ears, lead decision: one ear on a WELDED BRIDGE PLATE at node PM
% bridging PB-PM / PM-DHa, the other ear on an existing real tube. Rows = rr_setup (R05B / hosts11 rear rows on the real r6.3e frame) + ear-host rows
% (saddle 10, lever 45, arms centred 18 = raw SF >= 2 roller, forks off, usable travel >= 51.2) + |MR| band 0.89..1.3 + rod / damper out of plane <= 8 deg.
% Bridge plate BP-PM (left; right = mirror): 4.0 mm 4130 N, in the plane of the PB-PM / PM-DHa axes, corner gusset, legs 110 mm from the PM node centre
% along each axis (straight free edge), welded both sides along both tubes. Pseudo-tubes: 9 lines across the gusset parallel to the free edge
% (f = 0.2 .. 1.0 of the legs), r = 2.0 (half thickness), as pr_setup.m added the FUFAI plates to rp.realFrame.T. Plate = rocker host for the (c) rows.
R5 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5';
RR_EH = struct('saddle', 10, 'Lmax', 45, 'centre', 18, 'forks', false, 'travelMin', 51.2); RR_LABEL = 'RR5d';
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_setup.m');
% patched h11 copy: plate pseudo-tubes are rocker host for the (c) rows
s5 = fileread(fullfile(RA, 'evaluateActuationR_h11.m')); k5 = strfind(s5, 'if iDm.tube(1) > 0, hD(RF.hm.tubes(iDm.tube(1)).iT) = true; end');
s5 = [s5(1:k5 - 1) 'if isfield(RF, ''rockerHostExtra''), hP(RF.rockerHostExtra) = true; end, ' s5(k5:end)]; f5 = fopen(fullfile(R5, 'evaluateActuationR_h11.m'), 'w'); fwrite(f5, s5); fclose(f5);
addpath(R5, '-begin'); clear evaluateActuationR evaluateActuationR_h11; rehash path;
fprintf('rr5: evaluateActuationR -> %s | h11 -> %s | patch found %d\n', which('evaluateActuationR'), which('evaluateActuationR_h11'), ~isempty(k5));
% bridge plate v2 (RR5b): REAR-FACE plate BP-PM, 4.0 mm 4130 N, parallel to the PB-PM / PM-DHa plane, its front face tangent to the rear face of the post
% (offset r_post 15.875; 3.2 mm spacer strip / fillet to PM-DHa, r 12.7), welded along both tubes; outline in plate coords (a = down the post from PM, b = outboard)
% polygon (-40, 70) (110, 70) (110, -20) (-10, -85) (-40, -75): carries a flange 70 mm outboard of the post axis for the rocker ear. Pseudo-tubes: lines b = const
% every 10 mm clipped to the polygon, r = 2.0, at the plate mid-plane (offset 17.875 rearward).
PM = [1721.75 255 348.80]; PB = [1689.25 255 159.82]; DHa = [1721.75 64 421]; dP = (PB - PM) / norm(PB - PM); dL = (DHa - PM) / norm(DHa - PM); nF = cross(dP, dL); nF = nF / norm(nF); nR = -nF;
eb = cross(nR, dP); eb = eb / norm(eb); BP = struct('t', 4.0, 'off', 15.875 + 2.0, 'poly', [-35 20; 0 70; 60 70; 65 20; 20 0; 5 -62; -42 -62], 'nR', nR, 'ea', dP, 'eb', eb);
RF5 = cc.actuationExtra.rear.realFrame; n0 = size(RF5.T, 1); mn = {' (mirror image)', ''}; O = PM - BP.off * nR;   % RR5d: FRONT-face plate (front of the post / lateral; the rear ear stays on PB-PM)
for bq = -80:10:70
    aa = linspace(-60, 130, 400); in = inpolygon(aa, bq * ones(size(aa)), BP.poly(:, 1), BP.poly(:, 2)); if nnz(in) < 2, continue, end
    A = O + min(aa(in)) * dP + bq * eb; B = O + max(aa(in)) * dP + bq * eb;
    for m = [1 -1], RF5.T(end + 1, :) = [A .* [1 m 1], B .* [1 m 1], BP.t / 2]; RF5.names{end + 1, 1} = sprintf('BRIDGE BP-PM b%+d%s', bq, mn{(m > 0) + 1}); end
end
RF5.plateRows = (n0 + 1:size(RF5.T, 1))'; RF5.rockerHostExtra = RF5.plateRows(~contains(RF5.names(RF5.plateRows), 'mirror'));
cc.actuationExtra.rear.realFrame = RF5; cc.actuationExtra.rear.rodEndMisalign = 8; cc.actuationExtra.rear.motionRatioAbs = [0.89 1.3];
cc.actuationExtra.rear.rowsVersion = 'rearact5 RR5 (21 Nov 2026): RR3 rows + bridge plate BP-PM (one ear on plate, one on a tube) + MR 0.89..1.3 + out of plane <= 8';
rp = rankedParams(h11_car(Lq, S, cs, cc), 'rear'); fprintf('rr5: %d tubes incl. %d plate pseudo-tubes; host extra %d\n', size(rp.realFrame.T, 1), numel(RF5.plateRows), numel(RF5.rockerHostExtra));
fid = fopen(fullfile(R5, 'RR5d_seed_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
say('RR5d (FRONT face): rows %s | rear-face plate BP-PM t %.1f offset %.2f, rear normal %s, %d pseudo-lines per side\n', jsonencode(rp.earHost), BP.t, BP.off, mat2str(nR, 4), numel(RF5.plateRows) / 2);
c0 = rr_c; Z3 = load(fullfile(RA, 'RR3_seed.mat')); Z5 = load(fullfile(R5, 'RR5_seed.mat')); 
ST = {Z5.rr5_sd.c, 'RR5 (v1 plate) best'}; best = []; L5 = fullfile(R5, 'RR5d_seed_log.txt');
for k = 1:size(ST, 1)
    [dS, gS] = evaluateActuationR(ST{k, 1}, rp); say('\nstart %d %s: worst row %.2f, %d violated | MR %.3f\n', k, ST{k, 2}, max(gS), nnz(gS > 1e-6), dS.motionRatio);
    sd = h11_seed(ST{k, 1}, rp, 'rear', H11_HPR, 6, L5); sd.tag = ST{k, 2};
    [d, g, nm] = evaluateActuationR(sd.c, rp); [~, o] = sort(g, 'descend'); uu = (sd.c.rocker.p2 - sd.c.rocker.p1) / norm(sd.c.rocker.p2 - sd.c.rocker.p1);
    say('SEED %d: worst row %.3f, %d violated | MR %.3f prog %.3f travel %.1f | trans %.1f | oop rod %.1f damper %.1f | ears %s on %s / %s (assign %d) | arms axial %s | pivot load ratio %.2f\n', ...
        k, sd.gm, nnz(g > 1e-6), d.motionRatio, d.progression, d.usableTravel, d.transmissionAngleMin_deg, d.pushrodOutOfPlane_deg, d.damperOutOfPlane_deg, mat2str(d.earLever, 4), d.earHostTube{1}, d.earHostTube{2}, d.earAssign, mat2str(d.armAxial, 4), getfield_or(d, 'pivotLoadRatio', NaN));
    say('  points: p1 %s p2 %s | axis %s | RP %s RD %s | eye %s | rod outer %s\n', mat2str(sd.c.rocker.p1, 6), mat2str(sd.c.rocker.p2, 6), mat2str(uu, 4), mat2str(sd.c.rocker.pushrod, 6), mat2str(sd.c.rocker.damper, 6), mat2str(sd.c.damper.chassis, 6), mat2str(sd.c.pushrod.outer, 6));
    for j = o(1:min(14, numel(o)))', if g(j) > 1e-6, say('     %-58s %+.3f\n', nm{j}, g(j)); end, end
    sd.d = d; sd.g = g; sd.nm = nm; if isempty(best) || sd.gm < best.gm, best = sd; end
    if best.gm <= 1e-6, break, end
end
rr5_sd = best; save(fullfile(R5, 'RR5d_seed.mat'), 'rr5_sd', 'c0', 'BP', 'RF5', 'PM', 'PB', 'DHa', 'rp'); fclose(fid);
