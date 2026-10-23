function sweep = runCornerSweep(hp, d, thetaLvec, rackDisp)
%RUNCORNERSWEEP Sweep thetaL (assumed monotonically ordered) and solve each
%   step, seeding the loop-closure search from the NEIGHBOURING step's
%   solved angles (continuation). This keeps the solver on one continuous
%   kinematic branch across the sweep instead of possibly jumping between
%   the (generally multi-valued) loop equations' different valid roots from
%   one step to the next, which would otherwise show up as unphysical
%   jumps/spikes in derived quantities such as the motion ratio.
%
%   ORDER (2026-09-24, independent review R1-S3): the sweep starts at the
%   step nearest RIDE HEIGHT (thetaL = 0, where the reference pose is the
%   exact solution) and marches outward to both travel extremes, re-seeding
%   the second pass from the ride-height solution. It used to start at the
%   droop extreme with no seed, so where a travel extreme first loses its
%   solution depended on the sweep direction (11 of 101 steps differed
%   between -25 -> 25 and 25 -> -25).
%
%   BUG FIX (vs. the first version of this sweep): when the CORNER pose
%   does not converge, its solver output is a FALLBACK value (nearest-to-
%   zero residual), not a real solution - it must never be treated as
%   valid data. All derived metrics for that step (wheel travel, camber,
%   toe, caster, KPI, roll-centre height, scrub radius, trail, damper
%   length) are therefore left as NaN, so the sweep-metric plots show a
%   genuine gap instead of a misleading value. If only the BELLCRANK loop
%   fails (corner pose fine), the corner metrics are kept, damperLength is
%   NaN, and sweep.converged(i) is false with the bellcrank warning in
%   sweep.flags(i). The raw pose
%   (sweep.pose{i}) and bellcrank angle ARE still stored for every step,
%   converged or not, because they remain useful for visualising *why* a
%   configuration is over-articulated (see viz/plotAssembly3D.m and the
%   interactive explorer app).
n = numel(thetaLvec);
sweep = struct();
sweep.thetaL = thetaLvec;
sweep.pose = cell(1, n);
sweep.flags = repmat(struct('converged', true, 'warnings', {{}}), 1, n);
sweep.converged = true(1, n);
sweep.wheelTravel = nan(1, n);
sweep.camberDeg = nan(1, n);
sweep.toeDeg = nan(1, n);
sweep.casterDeg = nan(1, n);
sweep.kpiDeg = nan(1, n);
sweep.rcHeight = nan(1, n);
sweep.scrubRadius = nan(1, n);
sweep.casterTrail = nan(1, n);
sweep.damperLength = nan(1, n);
sweep.thetaBc = nan(1, n);

[~, i0] = min(abs(thetaLvec));
order = [i0:n, i0-1:-1:1];     % ride height outward: up the vector, then down
guess = [];         % corner-pose continuation seed
thetaBcGuess = [];  % bellcrank continuation seed
rideGuess = []; rideBcGuess = [];

for i = order
    if i == i0 - 1                 % start of the second (downward) pass
        guess = rideGuess;  thetaBcGuess = rideBcGuess;
    end
    [pose, flags] = solveCornerPose(hp, d, thetaLvec(i), rackDisp, guess);
    sweep.pose{i} = pose;
    sweep.flags(i) = flags;
    sweep.converged(i) = flags.converged;

    if flags.converged
        guess = struct('thetaU', pose.thetaU, 'thetaSpin', pose.thetaSpin);
        if i == i0, rideGuess = guess; end

        sweep.wheelTravel(i) = pose.wheelCenter(3) - hp.wheel.center0(3);
        % Per-side sign conventions (camber < 0 = top inboard, toe > 0 =
        % toe-out, KPI > 0 = top inboard, scrub > 0 = kingpin ground point
        % inboard of the contact patch) - fixed 2026-09-24, see
        % metrics/computeCamberToe.m.
        [sweep.camberDeg(i), sweep.toeDeg(i)] = computeCamberToe(pose.spinAxis, hp.side);
        [casterD, kpiD, kdirUp] = computeCasterKPI(pose.kingpinDir, hp.side);
        sweep.casterDeg(i) = casterD; sweep.kpiDeg(i) = kpiD;

        % Ground moves with travel: with a constant tyre radius it sits at
        % wheelCentre_z - R in the chassis frame (fixed 2026-09-24, finding
        % S4 - it used to be pinned at chassis Z = 0).
        contactPatch = pose.wheelCenter; contactPatch(3) = pose.wheelCenter(3) - hp.wheel.staticRadius;
        [sr, ct] = computeScrubCasterTrail(pose.LBJ, kdirUp, contactPatch, hp.side);
        sweep.scrubRadius(i) = sr; sweep.casterTrail(i) = ct;

        sweep.rcHeight(i) = computeRollCenterFV(hp, pose);
    end
    % else: leave this step's metrics as NaN (see bug-fix note above); the
    % continuation "guess" is also left untouched so the NEXT step still
    % searches from the last known-good solution rather than resetting.

    if isfield(hp, 'pushrod')
        % Always attempt the pushrod/bellcrank solve, even off an
        % unreliable (non-converged) corner pose, purely so the assembly
        % viewer/animation has *something* geometrically consistent to
        % show at every step. Only record damper length (used for the
        % motion-ratio curve) when BOTH the corner pose and the bellcrank
        % loop actually converged.
        pin = getPushrodInboardPoint(hp, pose);
        [thBc, dLen, convBc, warnBc] = solveBellcrank(hp, d, pin, thetaBcGuess);
        sweep.thetaBc(i) = thBc;
        if convBc
            thetaBcGuess = thBc;
        end
        if i == i0, rideBcGuess = thetaBcGuess; end
        if flags.converged && convBc
            sweep.damperLength(i) = dLen;
        end
        if ~convBc
            sweep.converged(i) = false;
            sweep.flags(i).converged = false;
            sweep.flags(i).warnings{end+1} = warnBc;
        end
    end
end
sweep.motionRatio = computeMotionRatios(sweep.wheelTravel, sweep.damperLength);
end
