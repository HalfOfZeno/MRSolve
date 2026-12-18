% pu_study.m (script; SHADOW runs/_dev/pushup; queue jobs) - PUSHROD-ON-UPRIGHT study (job 4), one axle per job: PU_AXLE = 'front' | 'rear'.
% Moves the pushrod outer point from the lower wishbone onto the upright (a ball-joint bracket on the kingpin line above the LBJ), with EXACT upright
% kinematics (pu_kin: the point rides the upright frame, not the arm) and refits only the rocker arm points (pushrod point, damper point) to the
% F05C / R05B row set: out-of-plane <= 8 deg, transmission >= 60 deg, MR >= 0.89 (rear: the R05B MR), progression >= 1 (target 1.05), lever cap 100, lever >= 30,
% usable travel >= 50 (rear 51.2), plus every PACKAGING row of evaluateActuationR (keep-outs, tubes, cockpit, hosts, i/e) at ride. Then the upright statics
% (LBJ / upper legs / tie rod / pushrod) per kN at the contact patch, arm- vs upright-mounted.
PUD = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\pushup';
if strcmp(PU_AXLE, 'front')
    clear st_eval; run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\steer\st_setup.m'); c0 = STB.c0; rp = STB.rp; MRmin = 0.89; trMin = 60; travMin = 50;
else
    run('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\rearact\rr_setup.m'); c0 = rr_c; rp = rr_rp; travMin = 51.2; trMin = 60;   % the lead's F05C row set on both axles (R05B itself was solved at 40 deg)
end
addpath(PUD, '-begin'); rehash path; fid = fopen(fullfile(PUD, ['pu_' PU_AXLE '_report.txt']), 'w'); say = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
[d0, g0, nm0] = evaluateActuationR(c0, rp); if strcmp(PU_AXLE, 'rear'), MRmin = d0.motionRatio - 0.01; end
K0 = pu_kin(c0, rp, c0.pushrod.outer, 'arm');
say('%s corner: suite rows MR %.4f prog %.4f travel %.2f transmission %.1f oop rod %.1f damper %.1f | pu_kin (arm) MR %.4f prog %.4f travel %.2f transmission %.1f oop %.1f / %.1f\n', PU_AXLE, d0.motionRatio, d0.progression, d0.usableTravel, ...
    d0.transmissionAngleMin_deg, d0.pushrodOutOfPlane_deg, d0.damperOutOfPlane_deg, K0.MR0, K0.prog, K0.usable, K0.transMin, K0.oopRod, K0.oopDamper);
pk = ~contains(nm0, {'usable travel', 'droop', 'bump >=', 'progression', 'motion ratio', 'transmission', 'rocker planar', 'rod-end misalignment', 'ride length', 'pushrod point within', 'pushrod to the other arm', 'pushrod angle', 'lever >= 30', 'lever cap', 'poses valid', 'ear host', 'centred', 'forks', 'pivot load ratio'});
say('packaging rows used: %d of %d (worst at the start %+.3f)\n', nnz(pk), numel(pk), max(g0(pk)));
P0 = solveTravelR(c0, 0, 0); LBJ = P0.LBJ; UBJ = P0.UBJ; TRO = P0.TRO; e1 = (UBJ - LBJ) / norm(UBJ - LBJ); v = TRO - LBJ; e2 = v - (v * e1') * e1; e2 = e2 / norm(e2); e3 = cross(e1, e2);
inb = [0 -1 0]; inb = inb - (inb * e1') * e1; inb = inb / norm(inb);
% 1. the r6.3e rocker with the pushrod point MOVED onto the upright, no refit (what changes by the mounting alone)
CAND = struct('name', {}, 'PO', {});
for aK = [20 35 50], for bI = [0 15]
    CAND(end + 1) = struct('name', sprintf('KP+%d, inboard %d', aK, bI), 'PO', LBJ + aK * e1 + bI * inb); %#ok<SAGROW>
end, end
CAND(end + 1) = struct('name', 'same point as the arm mount, on the upright', 'PO', c0.pushrod.outer);
R = struct([]);
fo = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', 1500, 'MaxIterations', 150, 'ConstraintTolerance', 1e-4, 'FiniteDifferenceStepSize', 1e-4);
for j = 1:numel(CAND)
    PO = CAND(j).PO; cj = c0; cj.pushrod.outer = PO;
    Ka = pu_kin(cj, rp, PO, 'upright');
    x0 = [c0.rocker.pushrod c0.rocker.damper]; lb = x0 - 60; ub = x0 + 60;
    obj = @(x) puObj(x, cj, rp, PO, d0.motionRatio);
    con = @(x) puCon(x, cj, rp, PO, MRmin, trMin, travMin, pk);
    try
        x = fmincon(obj, x0, [], [], [], [], lb, ub, con, fo);
    catch e
        say('  %s: refit ERROR %s\n', CAND(j).name, e.message); x = x0;
    end
    cx = cj; cx.rocker.pushrod = x(1:3); cx.rocker.damper = x(4:6); Kx = pu_kin(cx, rp, PO, 'upright'); [cc_, ~] = puCon(x, cj, rp, PO, MRmin, trMin, travMin, pk);
    [~, gx, nmx] = evaluateActuationR(cx, rp); gp = gx(pk); [gw, iw] = max(gp); nmp = nmx(pk);
    feas = max(cc_) <= 1e-3;
    say('%-44s moved only: MR %.3f prog %.3f travel %.1f trans %.1f oop %.1f/%.1f | REFIT %s: MR %.3f prog %.3f travel %.1f trans %.1f oop rod %.1f damper %.1f | levers %.1f / %.1f | worst packaging row %+.2f (%s) | PO vs LBJ path %.2f mm | rocker moved %.1f / %.1f mm\n', ...
        CAND(j).name, Ka.MR0, Ka.prog, Ka.usable, Ka.transMin, Ka.oopRod, Ka.oopDamper, puF(feas), Kx.MR0, Kx.prog, Kx.usable, Kx.transMin, Kx.oopRod, Kx.oopDamper, Kx.levRod, Kx.levDamper, gw, nmp{iw}, Kx.POvsLBJ, ...
        norm(x(1:3) - x0(1:3)), norm(x(4:6) - x0(4:6)));
    R(end + 1).name = CAND(j).name; R(end).PO = PO; R(end).moved = Ka; R(end).refit = Kx; R(end).x = x; R(end).feasible = feas; R(end).worstPack = gw; R(end).worstPackName = nmp{iw}; %#ok<SAGROW>
end
% 2. upright statics per kN at the contact patch: arm-mounted (pushrod on the lower arm: LBJ takes the rod force, the arm bends) vs upright-mounted
cp = [c0.wheel.center(1) c0.wheel.center(2) 0]; un = @(q) q / norm(q);
eU1 = un(c0.upper.mf - UBJ); eU2 = un(c0.upper.mr - UBJ); eT = un(c0.tie.inner - TRO); nLow = un(cross(c0.lower.mr - c0.lower.mf, LBJ - c0.lower.mf));
[~, ib] = min(abs([R.worstPack]) + 100 * ~[R.feasible]); POb = R(ib).PO; xb = R(ib).x; eP = un(xb(1:3) - POb); eP0 = un(c0.rocker.pushrod - c0.pushrod.outer);
for Fk = {[0 0 1000], [0 1000 0], [-1000 0 0]}
    F = Fk{1}; rU = UBJ - LBJ; rT = TRO - LBJ; rP = cp - LBJ;
    A = [eU1' eU2' eT' eye(3); cross(rU, eU1)' cross(rU, eU2)' cross(rT, eT)' zeros(3)]; xa = A \ (-[F'; cross(rP, F)']);
    rPO = POb - LBJ; B = [eU1' eU2' eT' eP' eye(3); cross(rU, eU1)' cross(rU, eU2)' cross(rT, eT)' cross(rPO, eP)' zeros(3); zeros(1, 4) nLow]; xu = B \ (-[F'; cross(rP, F)'; 0]);
    say('CP load %s N: ARM-mounted  LBJ %s (|%.0f|, normal to the lower-arm plane %.0f N -> carried by the arm as pushrod + bending) upper legs %.0f / %.0f tie %.0f\n', mat2str(F), mat2str(round(xa(4:6)')), norm(xa(4:6)), xa(4:6)' * nLow', xa(1), xa(2), xa(3));
    say('                       UPRIGHT-mounted LBJ %s (|%.0f|, in the arm plane only) pushrod %.0f N on the upright bracket, upper legs %.0f / %.0f tie %.0f\n', mat2str(round(xu(5:7)')), norm(xu(5:7)), xu(4), xu(1), xu(2), xu(3));
end
save(fullfile(PUD, ['pu_' PU_AXLE '.mat']), 'R', 'd0', 'K0'); fclose(fid);

function s = puF(b)
if b, s = 'FEASIBLE'; else, s = 'infeasible'; end
end
function J = puObj(x, c, rp, PO, MRt)
c.rocker.pushrod = x(1:3); c.rocker.damper = x(4:6);
try, K = pu_kin(c, rp, PO, 'upright'); J = ((K.MR0 - MRt) / 0.01)^2 + ((K.prog - 1.05) / 0.01)^2; catch, J = 1e4; end
end
function [cin, ceq] = puCon(x, c, rp, PO, MRmin, trMin, travMin, pk)
c.rocker.pushrod = x(1:3); c.rocker.damper = x(4:6); ceq = [];
try
    K = pu_kin(c, rp, PO, 'upright'); [~, g] = evaluateActuationR(c, rp);
    cin = [MRmin - K.MR0; 1 - K.prog; trMin - K.transMin; K.oopRod - 8; K.oopDamper - 8; K.levRod - 100; K.levDamper - 100; 30 - K.levRod; 30 - K.levDamper; travMin - K.usable; g(pk)];
catch
    cin = 1e3 * ones(10 + nnz(pk), 1);
end
cin(~isfinite(cin)) = 1e3;
end
