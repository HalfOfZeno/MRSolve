function sweep = runRollSweep(hpL, thetaVec, rackDisp)
%RUNROLLSWEEP Paired left/right roll sweep for one axle: solves BOTH the
%   left corner and its mirrored right counterpart at every step, and
%   reports the true two-sided roll-centre construction (see
%   metrics/computeRollCenterPaired.m) at each step.
%
%   SIGN CONVENTION (verified numerically, see docs/THEORY_AND_CODE_GUIDE.md
%   for the full derivation - this was previously an open question, flagged
%   in ASSUMPTIONS.md, and is now resolved): because config/mirrorHardpoints
%   negates Y but leaves axisDir = [1,0,0] unchanged, applying the SAME
%   signed thetaL to the left corner and to its mirrored right counterpart
%   produces OPPOSITE-SIGN wheel travel on the two sides (one bump, one
%   droop) - i.e. exactly a ROLL motion, not heave. So thetaVec here is a
%   single shared angle applied identically to both sides; do not negate it
%   for the right side. (Rack displacement, by contrast, IS mirrored -
%   negated for the right side - matching the existing convention already
%   used in computeAckermannSweep.m, because a steering rack's translation
%   is a shared physical motion, not a rotation about a per-side axis.)
%
%   Both sides use independent continuation seeds (their own previous
%   step's solution), exactly like core/runCornerSweep.m, so each stays on
%   its own physical branch across the sweep.
%
%   Also returns per-step camberChassisL/R, toeL/R, rollDeg (kinematic
%   body roll), camberGroundL/R (camber relative to the tilted ground), and
%   at ride height rollCamberCoeff [deg camber-to-ground per deg roll, outer
%   wheel] and rollSteerDegPerDeg [outer-wheel toe per deg roll].
hpR = mirrorHardpoints(hpL);
dL = deriveCornerGeometry(hpL);
dR = deriveCornerGeometry(hpR);

n = numel(thetaVec);
sweep = struct();
sweep.theta = thetaVec;
sweep.poseL = cell(1, n);
sweep.poseR = cell(1, n);
sweep.convL = true(1, n);
sweep.convR = true(1, n);
sweep.converged = true(1, n);
sweep.travelL = nan(1, n);
sweep.travelR = nan(1, n);
sweep.rcHeight = nan(1, n);
sweep.rcY = nan(1, n);
sweep.rcDegenerate = true(1, n);
sweep.camberChassisL = nan(1, n); sweep.camberChassisR = nan(1, n);
sweep.toeL = nan(1, n);           sweep.toeR = nan(1, n);

% ride height outward (same scheme as runCornerSweep.m, review R2-S3):
% start at the step nearest theta = 0, march up, then down re-seeded from it
[~, i0] = min(abs(thetaVec));
guessL = []; guessR = []; rideL = []; rideR = [];

for i = [i0:n, i0-1:-1:1]
    if i == i0 - 1
        guessL = rideL; guessR = rideR;
    end
    th = thetaVec(i);
    [poseL, flagsL] = solveCornerPose(hpL, dL, th, rackDisp, guessL);
    [poseR, flagsR] = solveCornerPose(hpR, dR, th, -rackDisp, guessR);

    sweep.poseL{i} = poseL;
    sweep.poseR{i} = poseR;
    sweep.convL(i) = flagsL.converged;
    sweep.convR(i) = flagsR.converged;
    sweep.converged(i) = flagsL.converged && flagsR.converged;

    if flagsL.converged
        guessL = poseToGuess(poseL);
        if i == i0, rideL = guessL; end
        sweep.travelL(i) = poseL.wheelCenter(3) - hpL.wheel.center0(3);
    end
    if flagsR.converged
        guessR = poseToGuess(poseR);
        if i == i0, rideR = guessR; end
        sweep.travelR(i) = poseR.wheelCenter(3) - hpR.wheel.center0(3);
    end

    if flagsL.converged && flagsR.converged
        [rcH, rcY, deg] = computeRollCenterPaired(hpL, poseL, hpR, poseR);
        sweep.rcHeight(i) = rcH;
        sweep.rcY(i) = rcY;
        sweep.rcDegenerate(i) = deg;
        [sweep.camberChassisL(i), sweep.toeL(i)] = computeCamberToe(poseL.spinAxis, 'L');
        [sweep.camberChassisR(i), sweep.toeR(i)] = computeCamberToe(poseR.spinAxis, 'R');
    end
end

% ---- Camber to the GROUND and roll steer (added 2026-09-24, independent
% review R3-S2). Body roll phi > 0 = the LEFT side down (left wheel in
% bump, a right-hand turn with the left wheel outside). The ground plane is
% tilted by phi relative to the chassis, so for SAE per-wheel camber
% (negative = top inboard):
%     camberGround_L = camberChassis_L + phi,   camberGround_R = camberChassis_R - phi
% (a wheel that stayed perpendicular to the chassis leans OUT of the turn
% by phi on the outside and IN on the inside). The roll-camber coefficient
% d(camberGround_outer)/d(phi) at ride height is 1 for a wheel rigidly
% following the body and 0 for perfect kinematic compensation; by symmetry
% the inside wheel changes by the negative of it.
sweep.rollDeg = atan2d(sweep.travelL - sweep.travelR, 2 * abs(hpL.wheel.center0(2)));
sweep.camberGroundL = sweep.camberChassisL + sweep.rollDeg;
sweep.camberGroundR = sweep.camberChassisR - sweep.rollDeg;
ok = ~isnan(sweep.camberGroundL) & ~isnan(sweep.rollDeg);
sweep.rollCamberCoeff = NaN;  sweep.rollSteerDegPerDeg = NaN;
if nnz(ok) >= 2
    phiOk = sweep.rollDeg(ok);  gOk = sweep.camberGroundL(ok);  tOk = sweep.toeL(ok);
    [~, order] = sort(abs(phiOk));
    near = false(size(phiOk));
    near(order(1:min(3, end))) = true;                          % at least the 3 steps nearest ride
    near = near | abs(phiOk) <= 1.0;                            % ... and everything within +-1 deg
    if nnz(near) >= 2
        pc = polyfit(phiOk(near), gOk(near), 1);  sweep.rollCamberCoeff = pc(1);
        pt = polyfit(phiOk(near), tOk(near), 1);  sweep.rollSteerDegPerDeg = pt(1);   % toe-out per deg roll (outer side = L for phi > 0)
    end
end
end
