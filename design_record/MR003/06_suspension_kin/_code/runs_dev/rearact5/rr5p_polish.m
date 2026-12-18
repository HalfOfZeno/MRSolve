% rr5p_polish.m (POLISH of the RR5 e115 seed-2 point, same rows as rr5_seed.m (v1 coplanar bridge-plate host rows, no limit relaxed); script; 21 Nov 2026, SHADOW runs/_dev/rearact5) - RR5 rear rocker ears, lead decision: one ear on a WELDED BRIDGE PLATE at node PM
% bridging PB-PM / PM-DHa, the other ear on an existing real tube. Rows = rr_setup (R05B / hosts11 rear rows on the real r6.3e frame) + ear-host rows
% (saddle 10, lever 45, arms centred 18 = raw SF >= 2 roller, forks off, usable travel >= 51.2) + |MR| band 0.89..1.3 + rod / damper out of plane <= 8 deg.
% Bridge plate BP-PM (left; right = mirror): 4.0 mm 4130 N, in the plane of the PB-PM / PM-DHa axes, corner gusset, legs 110 mm from the PM node centre
% along each axis (straight free edge), welded both sides along both tubes. Pseudo-tubes: 9 lines across the gusset parallel to the free edge
% (f = 0.2 .. 1.0 of the legs), r = 2.0 (half thickness), as pr_setup.m added the FUFAI plates to rp.realFrame.T. Plate = rocker host for the (c) rows.
R5 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact5';
RR_EH = struct('saddle', 10, 'Lmax', 45, 'centre', 18, 'forks', false, 'travelMin', 51.2); RR_LABEL = 'RR5p';
run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_setup.m');
% patched h11 copy: plate pseudo-tubes are rocker host for the (c) rows
s5 = fileread(fullfile(RA, 'evaluateActuationR_h11.m')); k5 = strfind(s5, 'if iDm.tube(1) > 0, hD(RF.hm.tubes(iDm.tube(1)).iT) = true; end');
s5 = [s5(1:k5 - 1) 'if isfield(RF, ''rockerHostExtra''), hP(RF.rockerHostExtra) = true; end, ' s5(k5:end)]; f5 = fopen(fullfile(R5, 'evaluateActuationR_h11.m'), 'w'); fwrite(f5, s5); fclose(f5);
addpath(R5, '-begin'); clear evaluateActuationR evaluateActuationR_h11; rehash path;
fprintf('rr5: evaluateActuationR -> %s | h11 -> %s | patch found %d\n', which('evaluateActuationR'), which('evaluateActuationR_h11'), ~isempty(k5));
% bridge plate
PM = [1721.75 255 348.80]; PB = [1689.25 255 159.82]; DHa = [1721.75 64 421]; dP = (PB - PM) / norm(PB - PM); dL = (DHa - PM) / norm(DHa - PM); BP = struct('t', 4.0, 'La', 110, 'Lb', 110, 'f', 0.2:0.1:1.0);
RF5 = cc.actuationExtra.rear.realFrame; n0 = size(RF5.T, 1); mn = {' (mirror image)', ''};
for f = BP.f
    A = PM + f * BP.La * dP; B = PM + f * BP.Lb * dL;
    for m = [1 -1], RF5.T(end + 1, :) = [A .* [1 m 1], B .* [1 m 1], BP.t / 2]; RF5.names{end + 1, 1} = sprintf('BRIDGE BP-PM f%.1f%s', f, mn{(m > 0) + 1}); end
end
RF5.plateRows = (n0 + 1:size(RF5.T, 1))'; RF5.rockerHostExtra = RF5.plateRows(~contains(RF5.names(RF5.plateRows), 'mirror'));
cc.actuationExtra.rear.realFrame = RF5; cc.actuationExtra.rear.rodEndMisalign = 8; cc.actuationExtra.rear.motionRatioAbs = [0.89 1.3];
cc.actuationExtra.rear.rowsVersion = 'rearact5 RR5 (21 Nov 2026): RR3 rows + bridge plate BP-PM (one ear on plate, one on a tube) + MR 0.89..1.3 + out of plane <= 8';
rp = rankedParams(h11_car(Lq, S, cs, cc), 'rear'); fprintf('rr5: %d tubes incl. %d plate pseudo-tubes; host extra %d\n', size(rp.realFrame.T, 1), numel(RF5.plateRows), numel(RF5.rockerHostExtra));
fid = fopen(fullfile(R5, 'RR5p_polish_report.txt'), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
Z5 = load(fullfile(R5, 'RR5_seed.mat')); c = Z5.rr5_sd.c; [d0, g0, nm] = evaluateActuationR(c, rp); say('start (e115 seed 2): worst %.4f, %d violated\n', max(g0), nnz(g0 > 1e-6));
best = struct('c', c, 'gm', max(g0), 'how', 'start'); t0 = tic;
try, [c1, gm1, i1] = feasSeed(c, rp, 'rear', 'actuation', 60000); say('feasSeed 60000: %.4f (exit %d, %.0f s)\n', gm1, i1.exitflag, toc(t0)); if gm1 < best.gm, best = struct('c', c1, 'gm', gm1, 'how', 'feasSeed'); end, catch e_, say('feasSeed: %s\n', e_.message); end
for k = 1:3, t1 = tic; try, [c2, gm2, i2] = h11_feasScaled(best.c, rp, 60000); say('h11_feasScaled pass %d: %.4f (exit %d, %.0f s)\n', k, gm2, i2.exitflag, toc(t1)); if gm2 < best.gm - 1e-4, best = struct('c', c2, 'gm', gm2, 'how', sprintf('scaled %d', k)); else, break, end, catch e_, say('scaled: %s\n', e_.message); break, end, if best.gm <= 1e-6, break, end, end
[d, g, nm] = evaluateActuationR(best.c, rp); [~, o] = sort(g, 'descend'); uu = (best.c.rocker.p2 - best.c.rocker.p1) / norm(best.c.rocker.p2 - best.c.rocker.p1);
say('POLISHED (%s): worst %.4f, %d violated | MR %.3f prog %.3f travel %.2f | trans %.1f | oop rod %.2f damper %.2f | ears %s on %s / %s | arms axial %s (centre %.2f) | PLR %.3f | halfSpan %.2f\n', best.how, best.gm, nnz(g > 1e-6), d.motionRatio, d.progression, d.usableTravel, d.transmissionAngleMin_deg, d.pushrodOutOfPlane_deg, d.damperOutOfPlane_deg, mat2str(d.earLever, 4), d.earHostTube{1}, d.earHostTube{2}, mat2str(d.armAxial, 4), d.armCentreOffset, d.pivotLoadRatio, norm(best.c.rocker.p2 - best.c.rocker.p1) / 2);
say('  points: p1 %s p2 %s | axis %s | RP %s RD %s | eye %s | rod outer %s\n', mat2str(best.c.rocker.p1, 7), mat2str(best.c.rocker.p2, 7), mat2str(uu, 5), mat2str(best.c.rocker.pushrod, 7), mat2str(best.c.rocker.damper, 7), mat2str(best.c.damper.chassis, 7), mat2str(best.c.pushrod.outer, 7));
for j = o(1:min(20, numel(o)))', if g(j) > 1e-6, say('     %-58s %+.4f\n', nm{j}, g(j)); end, end
rr5_sd = struct('c', best.c, 'gm', best.gm, 'd', d, 'g', g, 'nm', {nm}); save(fullfile(R5, 'RR5p_seed.mat'), 'rr5_sd'); fclose(fid);
