% e036 (front actuation B, seed only): PULLROD from the upper wishbone to a low rocker on the floor / bulkhead bay (hosts PL / BB / PX); full row set (transmission >= 75 deg). Hand-built start as e035.
clear PR_PULL H11_HPF; Z36 = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\cadpack\actuation\hp_F04G_R05B.mat'); H11_HPR = Z36.hpRear; hp = Z36.hpFront; un = @(v) v / norm(v);
N36 = getfield(load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\final\r6p3b_final.mat'), 'F6'); AN = N36.M.allNodes;
A = hp.upper.legPoints(1, :); B = hp.upper.legPoints(2, :); J = hp.upper.ballJoint0; ax = un(B - A); ft = A + ((J - A) * ax') * ax; outer = ft + 0.85 * (J - ft) - [0 0 15];
P0 = AN.PL + [-45 -12 45]; E = [-470 195 230]; r = un(P0 - outer); dd = un(E - P0); u = un(cross(r, dd)); er = un(cross(u, r)); ed = -un(cross(u, dd));
RP = P0 + 40 * er; RD = P0 + 55 * ed; Lride = norm(hp.bellcrank.damperArmPoint0 - hp.damper.chassisPoint); eye = RD + Lride * un(E - RD);
hp.pushrod.attachedTo = 'upper'; hp.pushrod.inboardOnArm = outer; hp.bellcrank.pivot = P0; hp.bellcrank.axisDir = u; hp.bellcrank.pushrodArmPoint0 = RP; hp.bellcrank.damperArmPoint0 = RD; hp.bellcrank.halfSpan = 25; hp.damper.chassisPoint = eye;
fprintf('PL %s | pullrod start: outer %s pivot %s axis %s RP %s RD %s eye %s (ride length %.1f)\n', mat2str(AN.PL, 6), mat2str(outer, 6), mat2str(P0, 6), mat2str(u, 4), mat2str(RP, 6), mat2str(RD, 6), mat2str(eye, 6), Lride);
PR_PULL = true; PR_HP0 = hp; PR_MU = 75; PR_NEXTRA = 6; LABEL = 'F05P'; cd('C:\Users\yoges\Documents\FSAE_SimSuite');
try, run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pullrod\pr_seed.m'); catch err, fprintf('ERROR %s\n', err.message); for kk = 1:numel(err.stack), fprintf('  %s line %d\n', err.stack(kk).name, err.stack(kk).line); end, end
