function [hpOut, xOut, fOut, diagOut] = fastCornerOptimizeAntiGeo(hpBase, hpOpp, vp, corner, thetaLvec, boundMm, tiltBoundDeg, swarmSize, swarmIters, penaltyWeight, checkPackaging, pkgThetaLvec, pkgRackRange, pkgClearanceMarginMm)
%FASTCORNEROPTIMIZEANTIGEO Sibling of main/fastCornerOptimize.m that ALSO
%   frees the wishbone chassis-axis tilt (config/hardpointFreeVariablesAntiGeo.m
%   / core/applyFreeVariablesAntiGeo.m - 2 extra scalar degrees of freedom,
%   +/-tiltBoundDeg each) and scores anti-dive (front, target 20-30%) /
%   anti-squat (rear, target 15-25%) via metrics/computeCornerDesignTargets.m's
%   opts.hp path. Added 2026-09-27 (Round 9d) - the team decided anti-dive/
%   anti-squat are real targets, not deferred, which requires non-flat
%   wishbone axes (see hardpointFreeVariablesAntiGeo.m's header for why the
%   shipped/prior-round geometry could never produce nonzero anti-geometry).
if nargin < 11 || isempty(checkPackaging), checkPackaging = true; end
if nargin < 12 || isempty(pkgThetaLvec), pkgThetaLvec = linspace(-25,25,5); end
if nargin < 13 || isempty(pkgRackRange), pkgRackRange = linspace(-15,15,3); end
if nargin < 14 || isempty(pkgClearanceMarginMm), pkgClearanceMarginMm = 5; end

[x0, lb, ub, fieldPaths] = hardpointFreeVariablesAntiGeo(hpBase, boundMm, tiltBoundDeg);
dOpp = deriveCornerGeometry(hpOpp);
sweepOpp = runCornerSweep(hpOpp, dOpp, thetaLvec, 0);
[~, iRideOpp] = min(abs(sweepOpp.thetaL));
oppositeMR = sweepOpp.motionRatio(iRideOpp);

    function [c, cVec] = penalizedObj(x)
        hp = applyFreeVariablesAntiGeo(hpBase, fieldPaths, x);
        d = deriveCornerGeometry(hp);
        sweep = runCornerSweep(hp, d, thetaLvec, 0);
        [cost, diag] = computeCornerDesignTargets(sweep, corner, vp, struct('oppositeMotionRatio', oppositeMR, 'hp', hp));
        cVec = [];
        if diag.feasible
            [~, iR] = min(abs(sweep.thetaL));
            shock = computeShockStrokeUsage(sweep.damperLength, vp.shockStrokeMax, sweep.wheelTravel, vp);
            cVec(end+1) = 50 - shock.usableTotalMm; %#ok<AGROW>
            cVec(end+1) = sweep.motionRatio(iR) + 0.01; %#ok<AGROW>
            if strcmpi(corner,'front')
                chassisPkg = computeChassisPackaging(hp, hpOpp, vp);
            else
                chassisPkg = computeChassisPackaging(hpOpp, hp, vp);
            end
            cVec(end+1) = -chassisPkg.worstClearanceMm; %#ok<AGROW>
            if checkPackaging
                travelWin = [-shock.usableDroopMm, shock.usableBumpMm];
                if strcmpi(corner,'front')
                    grid = runSteerBumpGrid(hp, d, pkgThetaLvec, pkgRackRange);
                else
                    grid = runSteerBumpGrid(hp, d, pkgThetaLvec, 0);
                end
                pkgClr = computePackagingClearance(hp, grid, travelWin);
                cVec(end+1) = pkgClearanceMarginMm - pkgClr.minClearanceMm; %#ok<AGROW>
            end
            cVec(end+1) = 0.90 - diag.fracConverged; %#ok<AGROW>
            % buildability (8 Oct 2026): kingpin length, apex angles, pivot
            % inclination, heave camber, ground clearance, front trail > 0
            cVec = [cVec, getfield_or(diag, 'hardMargins', [])]; %#ok<AGROW>
            % steer authority as a HARD constraint on the front (Phase 3, 2026-10-04): the
            % soft term alone let the swarm trade it away for bump steer (8.9 -> 3.2 deg)
            if strcmpi(corner, 'front')
                Tk = kinematicTargets('front', vp);
                sAuth = diag.maxSteerOuterDeg;                                  % OUTER wheel at full lock
                if ~isfinite(sAuth) || ~getfield_or(diag, 'steerFullLockConverged', true), sAuth = 0; end   % cannot reach full lock = no authority
                cVec(end+1) = (Tk.maxSteerOuterMin_deg - sAuth) / 2; %#ok<AGROW>   % 1 deg short = 50 at weight 200 (was /5: 8)
            end
        else
            cVec = 1e3*ones(1, 5 + double(checkPackaging));
        end
        c = cost + penaltyWeight*sum(max(cVec,0).^2);
    end

% held coordinates / tilt angles (opts.fixed, 16 Oct 2026): dropped from the
% swarm's vector and put back at their values on every evaluation
mask = false(size(x0));
if isstruct(boundMm) && isfield(boundMm, 'fixed'), mask = fixedMask(boundMm.fixed, corner, fieldPaths, 3, {'upper', 'lower'}); end
[xr0, lbr, ubr, expand] = reduceFixed(x0, lb, ub, mask);
if isempty(xr0), xOut = x0; fOut = penalizedObj(x0); else
swarmOpts = optimoptions('particleswarm', 'SwarmSize', swarmSize, 'MaxIterations', swarmIters, 'Display', 'off', 'UseParallel', false);
nVars = numel(xr0);
initSwarm = repmat(xr0, swarmSize, 1) + (rand(swarmSize, nVars)*2-1).*(ubr-lbr)*0.25;
initSwarm(1,:) = xr0;
initSwarm = min(max(initSwarm, lbr), ubr);
swarmOpts.InitialSwarmMatrix = initSwarm;
[xr, fOut] = particleswarm(@(v) penalizedObj(expand(v)), nVars, lbr, ubr, swarmOpts);
xOut = expand(xr);
end

hpOut = applyFreeVariablesAntiGeo(hpBase, fieldPaths, xOut);
dOut = deriveCornerGeometry(hpOut);
sweepOut = runCornerSweep(hpOut, dOut, thetaLvec, 0);
[~, diagOut] = computeCornerDesignTargets(sweepOut, corner, vp, struct('oppositeMotionRatio', oppositeMR, 'hp', hpOut));
% the hard-constraint margins at the answer (<= 0 satisfied): callers must
% not apply a geometry the penalty merely traded away (2026-10-05 review)
[~, cOut] = penalizedObj(xOut);
diagOut.constraints = cOut; diagOut.constraintsOk = all(cOut <= 1e-6);
end
