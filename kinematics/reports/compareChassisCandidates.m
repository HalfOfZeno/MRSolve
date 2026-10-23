function results = compareChassisCandidates(candidates)
%COMPARECHASSISCANDIDATES Run the full corner+vehicle analysis pipeline
%   (kinematics, roll balance/load transfer, packaging incl. the chassis-
%   structure keep-out screen, and the FSAE rules gate) across N candidate
%   chassis geometries, and print/return a side-by-side comparison table.
%   This is the main entry point for using this project as a NEW-CHASSIS
%   design tool: build candidates with config/makeChassisCandidate.m from
%   a baseline plus deltas (wheelbase/track/CG), then compare them here
%   before committing to one.
%
%   candidates: struct array, each element with fields hpF, hpR, vp, label
%   - build these with [hpF, hpR, vp, label] = makeChassisCandidate(...)
%   and pack them: candidates(i) = struct('hpF',hpF,'hpR',hpR,'vp',vp,'label',label);
%
%   Returns results, a struct array (one row per candidate) with the
%   headline numbers printed below, so you can dig into any candidate's
%   detail programmatically after the fact. Nothing here is a NEW
%   computation - every number reuses the exact same functions
%   main/runDesignAnalysis.m calls for a single geometry; this script's
%   only job is to run that same pipeline N times and line the results up
%   for comparison.
%
%   Each candidate reuses the SAME internal suspension linkage design
%   (motion ratios, bellcrank/pushrod geometry), rigidly relocated to that
%   candidate's wheelbase/track/CG - see config/makeChassisCandidate.m's
%   header for exactly what that does and does not model before trusting
%   these comparisons past a first-order trade-off screen.
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));

n = numel(candidates);
results = struct('label', {}, 'wheelbase', {}, 'trackFront', {}, 'trackRear', {}, ...
    'rulesPass', {}, 'rulesFailReasons', {}, 'pctFrontRoll', {}, 'rcHeightFront', {}, ...
    'rcHeightRear', {}, 'worstLinkClearanceMm', {}, 'chassisWorstClearanceMm', {}, ...
    'chassisAnyInside', {}, 'maxDamperUtilPct', {}, 'pctLLTFront', {}, ...
    'rollGradientDegPerG', {}, 'innerFrontWheelN', {}, 'rideFreqFrontHz', {}, 'rideFreqRearHz', {});

banner('CHASSIS CANDIDATE COMPARISON');
fprintf(['Comparing %d candidate chassis geometries. Each candidate reuses the\n' ...
    'SAME internal suspension linkage design (motion ratios, bellcrank,\n' ...
    'pushrod geometry) rigidly relocated to the candidate''s wheelbase/track/\n' ...
    'CG - see config/makeChassisCandidate.m''s header for exactly what that\n' ...
    'does and does not model. "Rules" below is the hard V.1.2/V.1.3.2/V.3.1.1/V.1.4.2\n' ...
    'gate (metrics/checkRulesGate.m); "ChassisClr" is the placeholder Side-\n' ...
    'Impact-Structure keep-out screen (metrics/computeChassisPackaging.m) -\n' ...
    'both explained in full in their own function headers.\n\n'], n);

for i = 1:n
    c = candidates(i);
    hpF = c.hpF; hpR = c.hpR; vp = c.vp; label = c.label;
    dF = deriveCornerGeometry(hpF); dR = deriveCornerGeometry(hpR);

    sweepF = runCornerSweep(hpF, dF, linspace(-25, 25, 101), 0);
    sweepR = runCornerSweep(hpR, dR, linspace(-25, 25, 101), 0);
    iRideF = findClosestIndex(sweepF.thetaL, 0);
    iRideR = findClosestIndex(sweepR.thetaL, 0);

    rollF = runRollSweep(hpF, linspace(-15, 15, 21), 0);
    rollR = runRollSweep(hpR, linspace(-15, 15, 21), 0);
    iRollZeroF = findClosestIndex(rollF.theta, 0);
    iRollZeroR = findClosestIndex(rollR.theta, 0);
    rcHeightFrontRide = rollF.rcHeight(iRollZeroF);
    rcHeightRearRide  = rollR.rcHeight(iRollZeroR);

    wheelRateF = computeWheelRate(vp.springRateFront, sweepF.motionRatio .^ 2);
    wheelRateR = computeWheelRate(vp.springRateRear,  sweepR.motionRatio .^ 2);
    [KphiFront, KphiRear, pctFrontRoll] = computeRollStiffness(vp, wheelRateF(iRideF), wheelRateR(iRideR));
    % mass/CG-dependent outputs (added 2026-09-24, independent review R1-S7:
    % a CG-height or mass candidate used to change nothing that was printed)
    lt = computeLoadTransfer(vp, rcHeightFrontRide, rcHeightRearRide, KphiFront, KphiRear, vp.exampleLatAccelG);
    mS = vp.totalMass - 4 * vp.unsprungMassPerCorner;
    rideF = computeRideFrequency(wheelRateF(iRideF), mS * vp.frontWeightFraction / 2, vp.tireVerticalRate);
    rideR = computeRideFrequency(wheelRateR(iRideR), mS * (1 - vp.frontWeightFraction) / 2, vp.tireVerticalRate);

    gridF = runSteerBumpGrid(hpF, dF, linspace(-25, 25, 11), linspace(-15, 15, 9));
    shockF = computeShockStrokeUsage(sweepF.damperLength, vp.shockStrokeMax, sweepF.wheelTravel, vp);
    shockR = computeShockStrokeUsage(sweepR.damperLength, vp.shockStrokeMax, sweepR.wheelTravel, vp);
    pkgF = computePackagingClearance(hpF, gridF, [-shockF.usableDroopMm, shockF.usableBumpMm]);
    gridR = runSteerBumpGrid(hpR, dR, linspace(-25, 25, 11), 0);      % rear too (review R3-S3)
    pkgR = computePackagingClearance(hpR, gridR, [-shockR.usableDroopMm, shockR.usableBumpMm]);

    chassisPkg = computeChassisPackaging(hpF, hpR, vp);
    gate = checkRulesGate(vp, sweepF, sweepR, pkgF);

    row.label = label;
    row.wheelbase = vp.wheelbase;
    row.trackFront = vp.trackFront;
    row.trackRear = vp.trackRear;
    row.rulesPass = gate.allPass;
    row.rulesFailReasons = gate.failReasons;
    row.pctFrontRoll = pctFrontRoll;
    row.rcHeightFront = rcHeightFrontRide;
    row.rcHeightRear = rcHeightRearRide;
    row.worstLinkClearanceMm = min(pkgF.minClearanceMm, pkgR.minClearanceMm);   % front or rear
    row.chassisWorstClearanceMm = chassisPkg.worstClearanceMm;
    row.chassisAnyInside = chassisPkg.anyInsideZone;
    row.maxDamperUtilPct = max(shockF.utilizationPct, shockR.utilizationPct);
    row.pctLLTFront = lt.pctLLTFront;
    row.rollGradientDegPerG = lt.rollAngleDeg / vp.exampleLatAccelG;
    row.innerFrontWheelN = lt.innerFrontWheelN;
    row.rideFreqFrontHz = rideF;
    row.rideFreqRearHz = rideR;
    results(end+1) = row; %#ok<AGROW>

    fprintf(['  [%2d] %-20s  WB=%6.1fmm  TF=%6.1fmm  TR=%6.1fmm  Rules:%-4s  ' ...
        'FrontRoll%%=%5.1f  RC F/R=%6.1f/%6.1f mm  LinkClr=%6.1fmm  ' ...
        'ChassisClr=%6.1fmm%-14s  DamperUtil=%3.0f%%\n'], ...
        i, label, vp.wheelbase, vp.trackFront, vp.trackRear, ternaryStr(gate.allPass, 'PASS', 'FAIL'), ...
        pctFrontRoll, rcHeightFrontRide, rcHeightRearRide, row.worstLinkClearanceMm, chassisPkg.worstClearanceMm, ...
        ternaryStr(chassisPkg.anyInsideZone, '  *IN SIS ZONE*', ''), row.maxDamperUtilPct);
    fprintf('        LLT front %.1f%%  roll %.2f deg/g  inner-front load %.0f N at %.1f g  ride %.2f/%.2f Hz\n', ...
        lt.pctLLTFront, row.rollGradientDegPerG, lt.innerFrontWheelN, vp.exampleLatAccelG, rideF, rideR);
    if ~gate.allPass
        for k = 1:numel(gate.failReasons)
            fprintf('        FAIL reason: %s\n', gate.failReasons{k});
        end
    end
end

banner('END OF CHASSIS CANDIDATE COMPARISON');
end

function s = ternaryStr(cond, a, b)
if cond
    s = a;
else
    s = b;
end
end

function banner(txt)
fprintf('\n%s\n%s\n%s\n', repmat('=', 1, 78), txt, repmat('=', 1, 78));
end
