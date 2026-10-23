function csweep = runLateralGSweep(hpFrontL, hpRearL, vp, ayGVec)
%RUNLATERALGSWEEP Quasi-static "whole car in a corner" sweep: for each
%   lateral acceleration in ayGVec (g's), finds the chassis roll angle via
%   the existing single-DOF roll model (metrics/computeLoadTransfer.m),
%   converts that ONE shared roll angle into each axle's own thetaL
%   (lower-wishbone) parameter via that axle's already-validated paired
%   roll-under-roll kinematics (core/runRollSweep.m), and solves all four
%   corners (FL/FR/RL/RR) at that condition.
%
%   STEERING-RACK DOF (added 2026-09-22 - see ASSUMED-STEER-# tags below,
%   and ASSUMPTIONS.md): the front axle's tie-rod inboard point is NO
%   LONGER fixed at rackDisp=0. core/solveCornerPose.m has always accepted
%   a rackDisp argument (used by metrics/computeAckermannSweep.m and
%   core/runSteerBumpGrid.m at the single-corner level) - this function now
%   uses that same machinery at the WHOLE-CAR level: for each ayG step, an
%   illustrative target outer-wheel steer angle (proportional placeholder
%   law ASSUMED-STEER-1: vp.steerOuterDegPerG deg per g -- no real
%   steering-ratio spec exists yet) is actually ACHIEVED by solving for the rack displacement that
%   produces it, via a one-time precomputed rack->steer-angle lookup
%   (ASSUMED-STEER-2: swept over +-vp.steeringRackTravelMm/2, see
%   config/vehicleParams.m - the team has since identified the actual
%   rack, a Narrco 15T, but its travel/length is still unconfirmed as of
%   2026-09-23, so this stays a PLACEHOLDER half-width for now, just a
%   named one instead of a bare literal; extrapolated beyond that if the
%   target isn't bracketed, since the real limit still isn't known). This
%   means the front wheels now
%   actually turn AND are simultaneously subjected to the roll-induced
%   bump/droop - the genuine combined steer x bump condition Section 3/4 of
%   main/runDesignAnalysis.m already flags as important at the single-
%   corner level, now also present in the whole-car animation/app. The
%   REAR axle is unaffected (its toe link is fixed-length, not
%   rack-actuated - see config/rearHardpoints.m).
%
%   SIGN CONVENTION (corrected 2026-09-24, solver code review finding S1):
%   ayG > 0 => the car is turning RIGHT, so the LEFT side is on the OUTSIDE
%   of the turn - which is exactly why the left wheels move into BUMP for
%   ayG > 0 (body rolls toward the outside; that roll direction comes from
%   core/runRollSweep.m's verified thetaL convention and is unchanged).
%   The previous header said "ayG>0 => the RIGHT side is on the outside";
%   that contradicted the roll direction and main/runCarDynamicsAnalysis.m.
%   It only looked consistent because the outer wheel was ALSO being picked
%   as "whichever wheel steers more" - in this pro-Ackermann geometry that
%   is the INNER wheel, so the two errors cancelled in the solved poses but
%   csweep.steerOuterDeg actually reported the INNER wheel's angle.
%
%   csweep.steerDeg is therefore now a REAL solved quantity (the actual
%   achieved outer-wheel toe angle, signed to match ayG's sign), not an
%   illustrative reference-only number - main/runCarDynamicsAnalysis.m and
%   viz/CarDynamicsExplorerApp.m have been updated to say so.
%
%   STILL NOT MODELLED: a driver "steering wheel angle" input distinct from
%   rack travel (no steering ratio / rack-and-pinion spec exists for this
%   car), and any transient/dynamic response (this whole project is
%   quasi-static, same as before).
%
%   Also a single rigid chassis is assumed (no torsional flex splitting the
%   front/rear roll angles apart) - see the comment in
%   metrics/computeLoadTransfer.m where rollAngleDeg is derived.
%
%   Inputs:
%     hpFrontL, hpRearL - left-side hardpoints (config/frontHardpoints.m,
%                         config/rearHardpoints.m); right side is derived
%                         via config/mirrorHardpoints.m.
%     vp                - config/vehicleParams.m
%     ayGVec             - vector of lateral accelerations to evaluate, g's
%                         (positive = a RIGHT-hand turn: the LEFT side is on
%                         the outside of the turn and the LEFT-side wheels
%                         move into BUMP - see the SIGN CONVENTION note above,
%                         consistent with core/runRollSweep.m's verified
%                         thetaL convention).
%
%   Output csweep (struct of arrays/cells, one entry per ayGVec element):
%     ayG, rollAngleDeg, steerDeg (real, see above), steerOuterDeg,
%     steerInnerDeg, rackFrontMm, pctLLTFront, loadTransfer (cell of the
%     full computeLoadTransfer.m result struct), thetaFront, thetaRear,
%     poseFL/poseFR/poseRL/poseRR (cell), thetaBcFL/FR/RL/RR,
%     convergedFL/FR/RL/RR (all four must converge for convergedAll(i)).
hpFrontR = mirrorHardpoints(hpFrontL);
hpRearR  = mirrorHardpoints(hpRearL);
dFrontL = deriveCornerGeometry(hpFrontL); dFrontR = deriveCornerGeometry(hpFrontR);
dRearL  = deriveCornerGeometry(hpRearL);  dRearR  = deriveCornerGeometry(hpRearR);

% ---- Build a theta -> kinematic-roll-angle lookup per axle, once, by
%      reusing the existing paired roll sweep (same construction already
%      relied on for roll-centre-under-roll elsewhere in this project).
thetaLookup = linspace(-20, 20, 41);
rollFront = runRollSweep(hpFrontL, thetaLookup, 0);
rollRear  = runRollSweep(hpRearL,  thetaLookup, 0);
phiKinFront = atan2d(rollFront.travelL - rollFront.travelR, vp.trackFront);
phiKinRear  = atan2d(rollRear.travelL  - rollRear.travelR,  vp.trackRear);
% (the inversions below go through safeInterp, which drops non-converged
% (NaN) lookup points and requires a monotone table -- review R2-S2)

% Ride-height (theta=0) roll-centre heights, for computeLoadTransfer's
% geometric term - reuse the paired sweep's own rcHeight at theta==0
% rather than a separate call, so this stays numerically consistent with
% the roll-angle-vs-theta lookup above.
idx0F = findClosestIndex(thetaLookup, 0);
idx0R = findClosestIndex(thetaLookup, 0);
rcHeightFront0 = rollFront.rcHeight(idx0F);
rcHeightRear0  = rollRear.rcHeight(idx0R);

% Wheel rate / roll stiffness at ride height (theta=0), from each axle's
% own corner sweep - matches the pattern in main/runDesignAnalysis.m.
[poseF0, flagsF0] = solveCornerPose(hpFrontL, dFrontL, 0, 0);
[poseR0, flagsR0] = solveCornerPose(hpRearL,  dRearL,  0, 0);
if ~flagsF0.converged || ~flagsR0.converged
    error('runLateralGSweep:rideHeight', 'Corner pose failed to converge at ride height (thetaL=0) - check hardpoints before running a lateral-g sweep.');
end
pinF0 = getPushrodInboardPoint(hpFrontL, poseF0);
pinR0 = getPushrodInboardPoint(hpRearL,  poseR0);
[~, damperLenF0] = solveBellcrank(hpFrontL, dFrontL, pinF0);
[~, damperLenR0] = solveBellcrank(hpRearL,  dRearL,  pinR0);
% Motion ratio needs a small travel delta to differentiate; reuse the same
% lookup sweep's damper-length-vs-travel via a quick local finite
% difference at theta=0 instead of pulling in a full corner sweep here.
dTheta = 0.5;
[poseFp] = solveCornerPose(hpFrontL, dFrontL, dTheta, 0);
[poseRp] = solveCornerPose(hpRearL,  dRearL,  dTheta, 0);
pinFp = getPushrodInboardPoint(hpFrontL, poseFp);
pinRp = getPushrodInboardPoint(hpRearL,  poseRp);
[~, damperLenFp] = solveBellcrank(hpFrontL, dFrontL, pinFp);
[~, damperLenRp] = solveBellcrank(hpRearL,  dRearL,  pinRp);
travelF0 = poseF0.wheelCenter(3) - hpFrontL.wheel.center0(3);
travelFp = poseFp.wheelCenter(3) - hpFrontL.wheel.center0(3);
travelR0 = poseR0.wheelCenter(3) - hpRearL.wheel.center0(3);
travelRp = poseRp.wheelCenter(3) - hpRearL.wheel.center0(3);
% Reuse computeMotionRatios.m (not a hand-rolled finite difference) so this
% matches, term for term, how main/runDesignAnalysis.m computes the same
% quantity from a full sweep - on a 2-point array its NaN-safe difference
% reduces to exactly this one-sided difference.
[~, installRatioFrontVec] = computeMotionRatios([travelF0 travelFp], [damperLenF0 damperLenFp]);
[~, installRatioRearVec]  = computeMotionRatios([travelR0 travelRp], [damperLenR0 damperLenRp]);
wheelRateFront = computeWheelRate(vp.springRateFront, installRatioFrontVec(1));
wheelRateRear  = computeWheelRate(vp.springRateRear,  installRatioRearVec(1));
[KphiFront, KphiRear] = computeRollStiffness(vp, wheelRateFront, wheelRateRear);

% ---- Steering rack lookup (NEW): sweep rack once at ride height (theta=0)
%      and record BOTH sides' actual solved steer (toe) angle, exactly the
%      way computeAckermannSweep.m already does at the single-corner level
%      - reused here so "which rack sign makes which side the outer wheel"
%      is determined empirically from the real closed-loop solve, never
%      hard-coded (this geometry's Ackermann sense is not assumed).
rackHalfWidth = vp.steeringRackTravelMm / 2;   % mm, ASSUMED-STEER-2 (see header)
rackLookup = linspace(-rackHalfWidth, rackHalfWidth, 81);
steerLLookup = nan(size(rackLookup));
steerRLookup = nan(size(rackLookup));
poseLLookup = cell(size(rackLookup));
poseRLookup = cell(size(rackLookup));
convLLookup = false(size(rackLookup));
convRLookup = false(size(rackLookup));
guessLk = []; guessRk = []; rideLk = []; rideRk = [];
[~, k0] = min(abs(rackLookup));           % zero rack outward (review R2-S2/S3)
for k = [k0:numel(rackLookup), k0-1:-1:1]
    if k == k0 - 1, guessLk = rideLk; guessRk = rideRk; end
    [poseLk, flagsLk] = solveCornerPose(hpFrontL, dFrontL, 0, rackLookup(k), guessLk);
    [poseRk, flagsRk] = solveCornerPose(hpFrontR, dFrontR, 0, -rackLookup(k), guessRk);
    poseLLookup{k} = poseLk; poseRLookup{k} = poseRk;
    convLLookup(k) = flagsLk.converged; convRLookup(k) = flagsRk.converged;
    if flagsLk.converged
        steerLLookup(k) = computeSteerAngle(poseLk.spinAxis);   % vehicle-frame, > 0 = left turn
        guessLk = poseToGuess(poseLk);
        if k == k0, rideLk = guessLk; end
    end
    if flagsRk.converged
        steerRLookup(k) = computeSteerAngle(poseRk.spinAxis);
        guessRk = poseToGuess(poseRk);
        if k == k0, rideRk = guessRk; end
    end
end
% Turn direction of each rack position, from the sign of the COMMON steer
% angle (both wheels steer the same way). Both masks include the straight-
% ahead point so interpolation down to zero steer is always bracketed.
% (Fixed 2026-09-24: previously "outer = whichever wheel steers more", see
% the SIGN CONVENTION note in the header.)
steerCommonLookup = steerLLookup + steerRLookup;
turnsRightLookup = steerCommonLookup <= 0;
turnsLeftLookup  = steerCommonLookup >= 0;

n = numel(ayGVec);
csweep = struct();
csweep.ayG = ayGVec;
csweep.rollAngleDeg = nan(1, n);
csweep.steerDeg = nan(1, n);
csweep.steerOuterDeg = nan(1, n);
csweep.steerInnerDeg = nan(1, n);
csweep.rackFrontMm = nan(1, n);
csweep.pctLLTFront = nan(1, n);
csweep.loadTransfer = cell(1, n);
csweep.thetaFront = nan(1, n);
csweep.thetaRear = nan(1, n);
csweep.poseFL = cell(1, n); csweep.poseFR = cell(1, n);
csweep.poseRL = cell(1, n); csweep.poseRR = cell(1, n);
csweep.thetaBcFL = nan(1, n); csweep.thetaBcFR = nan(1, n);
csweep.thetaBcRL = nan(1, n); csweep.thetaBcRR = nan(1, n);
csweep.convergedFL = false(1, n); csweep.convergedFR = false(1, n);
csweep.convergedRL = false(1, n); csweep.convergedRR = false(1, n);
csweep.convergedAll = false(1, n);

guessRL = []; guessRR = [];   % continuation across ayG steps (rear never takes rack)
bcFL = []; bcFR = []; bcRL = []; bcRR = [];

steerPerG = 25 / 1.5;                                % ASSUMED-STEER-1 fallback
if isfield(vp, 'steerOuterDegPerG') && ~isempty(vp.steerOuterDegPerG), steerPerG = vp.steerOuterDegPerG; end
csweep.camberGroundFL = nan(1, n); csweep.camberGroundFR = nan(1, n);
csweep.camberGroundRL = nan(1, n); csweep.camberGroundRR = nan(1, n);
csweep.rollKinFrontDeg = nan(1, n); csweep.rollKinRearDeg = nan(1, n);

for i = 1:n
    ayG = ayGVec(i);
    lt = computeLoadTransfer(vp, rcHeightFront0, rcHeightRear0, KphiFront, KphiRear, ayG);
    csweep.loadTransfer{i} = lt;
    csweep.rollAngleDeg(i) = lt.rollAngleDeg;
    csweep.pctLLTFront(i) = lt.pctLLTFront;

    % ---- Target outer-wheel steer angle (ASSUMED-STEER-1, see header) and
    %      the rack displacement that actually achieves it, found by
    %      inverting the precomputed lookup above restricted to whichever
    %      rack-sign half currently makes the DESIRED side the outer one.
    targetOuterDeg = steerPerG * abs(ayG);          % fixed deg/g law (review R3-S5)
    wantLeftOuter = ayG >= 0;   % ayG > 0 = right-hand turn -> LEFT wheel is outer
    if wantLeftOuter
        mask = turnsRightLookup;
        outerAngleLookup = abs(steerLLookup);
    else
        mask = turnsLeftLookup;
        outerAngleLookup = abs(steerRLookup);
    end
    mask = mask & ~isnan(outerAngleLookup);
    if any(mask) && targetOuterDeg > 0
        rackMasked = rackLookup(mask);
        outerMasked = outerAngleLookup(mask);
        [outerSorted, sortIdx] = sort(outerMasked);
        rackSorted = rackMasked(sortIdx);
        % de-duplicate any repeated outer-angle values (interp1 requires
        % strictly unique sample points) by keeping the first occurrence.
        [outerSorted, uIdx] = unique(outerSorted, 'stable');
        rackSorted = rackSorted(uIdx);
        if numel(outerSorted) >= 2
            rackDispFront = interp1(outerSorted, rackSorted, targetOuterDeg, 'linear', 'extrap');
        else
            rackDispFront = 0;
        end
    else
        rackDispFront = 0;
    end
    csweep.rackFrontMm(i) = rackDispFront;

    thetaFront = safeInterp(phiKinFront, thetaLookup, lt.rollAngleDeg);
    thetaRear  = safeInterp(phiKinRear,  thetaLookup, lt.rollAngleDeg);
    csweep.thetaFront(i) = thetaFront;
    csweep.thetaRear(i) = thetaRear;

    % ---- Front axle: TWO-STAGE solve (NEW, needed for the steering DOF).
    %      Naive single-stage continuation (seeding straight from the
    %      PREVIOUS ayG step's solved angles, as the rest of this project
    %      always has) broke here specifically: consecutive ayG steps now
    %      change BOTH thetaFront (bump) AND rackDispFront (steer)
    %      simultaneously, and the two together can carry the guess far
    %      enough from the new root that solveCornerPose's tighter
    %      continuation scan window (+-20 deg, vs +-60 deg with no guess)
    %      misses it - caught by tests/test_carDynamics.m's existing
    %      ayG=0 ride-height regression test. Fixed by decoupling the two
    %      effects: Stage A finds a good steer-ONLY seed at thetaL=0 for
    %      the exact target rackDispFront, itself seeded from the CLOSEST
    %      point on the already-converged rack lookup above (grid spacing
    %      ~1mm, so this stays within the tight-scan window reliably);
    %      Stage B then adds thetaFront via the same bump-only
    %      continuation this project already relies on everywhere else.
    [~, kNearest] = min(abs(rackLookup - rackDispFront));
    if convLLookup(kNearest)
        seedL0 = poseToGuess(poseLLookup{kNearest});
    else
        seedL0 = [];
    end
    if convRLookup(kNearest)
        seedR0 = poseToGuess(poseRLookup{kNearest});
    else
        seedR0 = [];
    end
    [poseL0, flagsL0] = solveCornerPose(hpFrontL, dFrontL, 0, rackDispFront, seedL0);
    [poseR0, flagsR0] = solveCornerPose(hpFrontR, dFrontR, 0, -rackDispFront, seedR0);
    if flagsL0.converged, guessFL = poseToGuess(poseL0); else, guessFL = []; end
    if flagsR0.converged, guessFR = poseToGuess(poseR0); else, guessFR = []; end

    [poseFL, flagsFL] = solveCornerPose(hpFrontL, dFrontL, thetaFront, rackDispFront, guessFL);
    [poseFR, flagsFR] = solveCornerPose(hpFrontR, dFrontR, thetaFront, -rackDispFront, guessFR);

    % ---- Stages C/D (2026-09-24, independent review R2-S2 / R3-S4),
    %      alternated twice: C refines the rack at the ACTUAL thetaFront so
    %      the outer wheel reaches the target steer (the lookup inverted it
    %      at thetaL = 0: 25 deg asked, 31 deg achieved at 1.5 g); D then
    %      corrects thetaFront so the front axle's kinematic roll matches
    %      the body roll again (steering jacks the front wheels, which left
    %      the "rigid" chassis twisted by ~0.14 deg at 1.5 g).
    for pass = 1:2
        if targetOuterDeg > 0 && flagsFL.converged && flagsFR.converged
            r0 = rackDispFront;  s0 = outerSteer(poseFL, poseFR, wantLeftOuter);
            r1 = min(max(r0 + (targetOuterDeg - s0) * lookupSlope(rackLookup, outerAngleLookup, mask, targetOuterDeg), ...
                         -rackHalfWidth), rackHalfWidth);
            for it = 1:5
                if abs(targetOuterDeg - s0) < 0.01 || r1 == r0, break; end
                [pL1, fL1] = solveCornerPose(hpFrontL, dFrontL, thetaFront,  r1, poseToGuess(poseFL));
                [pR1, fR1] = solveCornerPose(hpFrontR, dFrontR, thetaFront, -r1, poseToGuess(poseFR));
                if ~(fL1.converged && fR1.converged), break; end
                s1 = outerSteer(pL1, pR1, wantLeftOuter);
                poseFL = pL1; flagsFL = fL1; poseFR = pR1; flagsFR = fR1;
                rNew = r1;
                if abs(s1 - s0) > 1e-9
                    rNew = min(max(r1 + (targetOuterDeg - s1) * (r1 - r0) / (s1 - s0), -rackHalfWidth), rackHalfWidth);
                end
                r0 = r1; s0 = s1; r1 = rNew;
            end
            rackDispFront = r0;
            csweep.rackFrontMm(i) = rackDispFront;
        end
        if flagsFL.converged && flagsFR.converged && ayG ~= 0
            phi0 = axleRoll(poseFL, poseFR, hpFrontL);
            th0 = thetaFront;
            th1 = th0 + (lt.rollAngleDeg - phi0) * rollSlope(phiKinFront, thetaLookup, lt.rollAngleDeg);
            for it = 1:4
                if abs(lt.rollAngleDeg - phi0) < 1e-3 || th1 == th0, break; end
                [pL1, fL1] = solveCornerPose(hpFrontL, dFrontL, th1,  rackDispFront, poseToGuess(poseFL));
                [pR1, fR1] = solveCornerPose(hpFrontR, dFrontR, th1, -rackDispFront, poseToGuess(poseFR));
                if ~(fL1.converged && fR1.converged), break; end
                phi1 = axleRoll(pL1, pR1, hpFrontL);
                poseFL = pL1; flagsFL = fL1; poseFR = pR1; flagsFR = fR1;
                thNew = th1;
                if abs(phi1 - phi0) > 1e-9, thNew = th1 + (lt.rollAngleDeg - phi1) * (th1 - th0) / (phi1 - phi0); end
                th0 = th1; phi0 = phi1; th1 = thNew;
            end
            thetaFront = th0;
            csweep.thetaFront(i) = thetaFront;
        end
    end

    [poseRL, flagsRL] = solveCornerPose(hpRearL,  dRearL,  thetaRear,  0, guessRL);
    [poseRR, flagsRR] = solveCornerPose(hpRearR,  dRearR,  thetaRear,  0, guessRR);
    csweep.poseFL{i} = poseFL; csweep.poseFR{i} = poseFR;
    csweep.poseRL{i} = poseRL; csweep.poseRR{i} = poseRR;
    csweep.convergedFL(i) = flagsFL.converged; csweep.convergedFR(i) = flagsFR.converged;
    csweep.convergedRL(i) = flagsRL.converged; csweep.convergedRR(i) = flagsRR.converged;
    csweep.convergedAll(i) = flagsFL.converged && flagsFR.converged && flagsRL.converged && flagsRR.converged;

    % camber to the GROUND per corner (review R3-S2): ayG > 0 (right turn)
    % puts the LEFT side down, rolling the ground by +phi relative to the
    % chassis, so camberGround_L = camberChassis_L + phi, _R = ... - phi
    % (phi = each axle's own kinematic roll from its solved poses)
    if flagsFL.converged && flagsFR.converged
        phiF = axleRoll(poseFL, poseFR, hpFrontL);  csweep.rollKinFrontDeg(i) = phiF;
        csweep.camberGroundFL(i) = computeCamberToe(poseFL.spinAxis, 'L') + phiF;
        csweep.camberGroundFR(i) = computeCamberToe(poseFR.spinAxis, 'R') - phiF;
    end
    if flagsRL.converged && flagsRR.converged
        phiR = axleRoll(poseRL, poseRR, hpRearL);   csweep.rollKinRearDeg(i) = phiR;
        csweep.camberGroundRL(i) = computeCamberToe(poseRL.spinAxis, 'L') + phiR;
        csweep.camberGroundRR(i) = computeCamberToe(poseRR.spinAxis, 'R') - phiR;
    end

    if flagsRL.converged, guessRL = struct('thetaU', poseRL.thetaU, 'thetaSpin', poseRL.thetaSpin); end
    if flagsRR.converged, guessRR = struct('thetaU', poseRR.thetaU, 'thetaSpin', poseRR.thetaSpin); end

    % Actual achieved steer angles from the real solved pose (may differ
    % slightly from targetOuterDeg since bump+steer interact) - report
    % these, not the target, so csweep.steerDeg is a genuinely solved
    % quantity rather than an aspiration.
    if flagsFL.converged
        steerLActual = computeSteerAngle(poseFL.spinAxis);
    else
        steerLActual = NaN;
    end
    if flagsFR.converged
        steerRActual = computeSteerAngle(poseFR.spinAxis);
    else
        steerRActual = NaN;
    end
    if wantLeftOuter
        csweep.steerOuterDeg(i) = abs(steerLActual);
        csweep.steerInnerDeg(i) = abs(steerRActual);
    else
        csweep.steerOuterDeg(i) = abs(steerRActual);
        csweep.steerInnerDeg(i) = abs(steerLActual);
    end
    csweep.steerDeg(i) = sign(ayG + eps) * csweep.steerOuterDeg(i);

    if isfield(hpFrontL, 'pushrod')
        pinFL = getPushrodInboardPoint(hpFrontL, poseFL);
        pinFR = getPushrodInboardPoint(hpFrontR, poseFR);
        [bcFL, ~, ~] = solveBellcrank(hpFrontL, dFrontL, pinFL, bcFL);
        [bcFR, ~, ~] = solveBellcrank(hpFrontR, dFrontR, pinFR, bcFR);
        csweep.thetaBcFL(i) = bcFL; csweep.thetaBcFR(i) = bcFR;
    end
    if isfield(hpRearL, 'pushrod')
        pinRL = getPushrodInboardPoint(hpRearL, poseRL);
        pinRR = getPushrodInboardPoint(hpRearR, poseRR);
        [bcRL, ~, ~] = solveBellcrank(hpRearL, dRearL, pinRL, bcRL);
        [bcRR, ~, ~] = solveBellcrank(hpRearR, dRearR, pinRR, bcRR);
        csweep.thetaBcRL(i) = bcRL; csweep.thetaBcRR(i) = bcRR;
    end
end
end

function s = outerSteer(poseL, poseR, wantLeftOuter)
% magnitude of the OUTSIDE front wheel's vehicle-frame steer angle
if wantLeftOuter
    s = abs(computeSteerAngle(poseL.spinAxis));
else
    s = abs(computeSteerAngle(poseR.spinAxis));
end
end

function slope = lookupSlope(rack, outer, mask, target)
% d(rack)/d(outer angle) near the target, from the thetaL = 0 lookup
ok = mask & ~isnan(outer);
x = outer(ok); y = rack(ok);
[x, idx] = sort(x); y = y(idx);
[x, u] = unique(x, 'stable'); y = y(u);
if numel(x) < 2
    slope = 0; return
end
slope = (interp1(x, y, target + 0.5, 'linear', 'extrap') - interp1(x, y, target - 0.5, 'linear', 'extrap'));
end

function yq = safeInterp(x, y, xq)
% interp1 over the finite, strictly monotone part of a lookup table
ok = isfinite(x) & isfinite(y);
x = x(ok); y = y(ok);
[x, idx] = sort(x); y = y(idx);
[x, u] = unique(x, 'stable'); y = y(u);
if numel(x) < 2
    yq = NaN; return
end
yq = interp1(x, y, xq, 'linear', 'extrap');
end

function phi = axleRoll(poseL, poseR, hpL)
% kinematic roll of one axle from its two solved poses [deg], > 0 = left side down
phi = atan2d(poseL.wheelCenter(3) - poseR.wheelCenter(3), 2 * abs(hpL.wheel.center0(2)));
end

function k = rollSlope(phiKin, thetaLookup, phi)
% d(thetaL)/d(roll) of the roll lookup near phi
k = safeInterp(phiKin, thetaLookup, phi + 0.25) - safeInterp(phiKin, thetaLookup, phi - 0.25);
k = k / 0.5;
end
