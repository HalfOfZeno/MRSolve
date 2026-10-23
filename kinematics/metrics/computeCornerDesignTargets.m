function [cost, diag] = computeCornerDesignTargets(sweep, corner, vp, opts)
%COMPUTECORNERDESIGNTARGETS "LTS-informed balanced defaults" scoring for
%   main/optimizeHardpoints.m: a single scalar cost built from FSAE-typical
%   kinematic targets (camber gain, roll-centre height/migration, motion
%   ratio, scrub/caster/KPI) plus a roll-balance term sourced from the
%   separate FSAE_LTS project's own validated finding (see below). Front-
%   only Ackermann scoring is added by optimizeHardpoints.m itself, not
%   here (it needs the mirrored L/R pair, which this single-corner
%   function does not have).
%
%   Why these targets, and not something pulled from FSAE_LTS's tire
%   model: FSAE_LTS's Pacejka coefficients are explicitly generic/
%   representative (real FSAE TTC data is NDA'd/de-identified - see
%   claude/FSAE_LTS_placeholder_inventory.md section 2), so there is no
%   "true optimal camber for THIS tyre" number to source from it - a
%   standard FSAE double-wishbone heuristic is just as well-grounded as
%   anything LTS's tire model could currently offer. The ONE place LTS
%   genuinely does have a validated, lap-time-checked number is the
%   front/rear roll-STIFFNESS split (the roll-balance term below) - that
%   one is deliberately sourced from LTS; every other term below is a
%   standard FSAE heuristic, labelled as such.
%
%   opts fields (all optional):
%     .oppositeMotionRatio - |motion ratio| at ride of the OTHER axle,
%         held FIXED at its current baseline value since the team chose to
%         optimize front and rear SEPARATELY, not jointly, this round -
%         see main/optimizeHardpoints.m's header for why this is still a
%         real, LTS-sourced target even under that scope choice.
%     .weights - struct overriding any of the default term weights below
%
%   Returns cost (lower is better) and diag (every raw metric + per-term
%   score, for reporting). diag.feasible = false (and a large punitive
%   cost) if the candidate did not converge cleanly enough across the
%   sweep to trust any of the metrics below.
if nargin < 4, opts = struct(); end
w = defaultWeights();
if isfield(opts, 'weights') && ~isempty(opts.weights)
    fn = fieldnames(opts.weights);
    for i = 1:numel(fn), w.(fn{i}) = opts.weights.(fn{i}); end
end

iRide = findClosestLocal(sweep.thetaL, 0);
diag = struct();

% ---- Feasibility gate: convergence across the whole sweep -----------------
fracConverged = mean(sweep.converged);
diag.fracConverged = fracConverged;
if fracConverged < 0.90 || ~sweep.converged(iRide)
    cost = 1e6 * (1.90 - fracConverged);
    diag.cost = cost;
    diag.feasible = false;
    diag.camberGainDegPerMm = NaN; diag.rcHeightMm = NaN; diag.rcMigrationMm = NaN;
    diag.motionRatioAtRide = NaN; diag.mrProgressivity = NaN; diag.scrubRadiusMm = NaN;
    diag.casterDeg = NaN; diag.kpiDeg = NaN; diag.pctFrontRoll = NaN;
    diag.bumpSteerDegPerMm = NaN; diag.maxSteerOuterDeg = NaN; diag.maxSteerInnerDeg = NaN; diag.scoreBumpSteer = 10; diag.scoreSteer = 10;
    diag.rackTravelUsed_mm = NaN; diag.rackTravelForTarget_mm = NaN; diag.steerFullLockConverged = false; diag.ackermannPct_fullLock = NaN; diag.scoreAckermann = 0;
    diag.trailMm = NaN; diag.scoreTrail = 10; diag.scoreRim = 0; diag.scoreStandoff = 0; diag.linkage = struct(); diag.hardMargins = []; diag.hardMarginNames = {};
    return;
end
diag.feasible = true;

% ---- Camber gain (deg per mm of bump travel, near ride) -------------------
% Target: a moderate NEGATIVE slope (top-of-wheel-inboard-in-bump), a
% common FSAE starting band for a ~230mm-radius tyre/travel combination -
% "recover roughly half the body-roll angle as camber", the same rule of
% thumb already used in docs/THEORY_AND_CODE_GUIDE.md's camber-gain
% section. NOT sourced from LTS (see header) - a standard heuristic.
camberSlope = localSlope(sweep.wheelTravel, sweep.camberDeg, iRide);
diag.camberGainDegPerMm = camberSlope;
T = kinematicTargets(corner, vp);        % single source of the target bands (opt/kinematicTargets.m); hairpin steer target from the car's dimensions
targetCamber = T.camberGain_degPerMm; toleranceCamber = T.camberGainTol_degPerMm;
scoreCamber = ((camberSlope - targetCamber) / toleranceCamber)^2;

% ---- Roll-centre height (mm) and migration (mm over the travel window) ----
% Target band: front 25-50mm, rear 50-75mm above ground at ride - common
% FSAE starting points (front lower for less jacking under combined
% cornering, rear somewhat higher to help lateral load transfer/traction
% off-corner). A standard heuristic, not LTS-sourced.
rcRide = sweep.rcHeight(iRide);
diag.rcHeightMm = rcRide;
targetRC = T.rcHeight_mm;
rcMid = mean(targetRC); rcHalfWidth = diff(targetRC)/2;
if isnan(rcRide)
    scoreRC = 10;
else
    scoreRC = max(0, (abs(rcRide - rcMid) - rcHalfWidth) / rcHalfWidth)^2;
end

validRC = sweep.rcHeight(~isnan(sweep.rcHeight));
if isempty(validRC)
    rcMigration = NaN; scoreRCMigration = 10;
else
    rcMigration = max(validRC) - min(validRC);
    scoreRCMigration = (rcMigration / T.rcMigrationMax_mm)^2;   % target: flat RC path, <~40mm over the demo sweep
end
diag.rcMigrationMm = rcMigration;

% ---- Motion ratio: magnitude near ride + mild bump-progressivity ----------
% Target |MR| at ride in 0.9-1.3 (keeps damper velocity/force in a sane
% range for a typical FSAE pushrod/bellcrank - standard heuristic; LTS's
% own damper-force-relevant physics all live in THIS project, per
% README.md Section 2b, not in LTS). Sign (<0, compresses in bump) is
% enforced as a HARD constraint (V.3.1.1) in optimizeHardpoints.m's
% nonlcon, not scored here.
mrRide = sweep.motionRatio(iRide);
diag.motionRatioAtRide = mrRide;
if isnan(mrRide)
    scoreMR = 10; scoreProgressivity = 0; progressivity = NaN;
else
    targetMR = T.motionRatioAbs;
    mrMag = abs(mrRide);
    mrMid = mean(targetMR); mrHalfWidth = diff(targetMR)/2;
    scoreMR = max(0, (abs(mrMag - mrMid) - mrHalfWidth) / mrHalfWidth)^2;

    validMR = ~isnan(sweep.motionRatio);
    bumpIdx = validMR & sweep.wheelTravel > 0;
    if any(bumpIdx)
        mrMaxBump = max(abs(sweep.motionRatio(bumpIdx)));
        progressivity = mrMaxBump - mrMag;   % >0 = progressive (good), a common FSAE preference
    else
        progressivity = 0;
    end
    scoreProgressivity = max(0, -progressivity / 0.2)^2;   % only penalise REGRESSIVE installs
end
diag.mrProgressivity = progressivity;

% ---- Scrub / caster / KPI: keep within normal FSAE bands -------------------
scrubRide = sweep.scrubRadius(iRide);
casterRide = sweep.casterDeg(iRide);
kpiRide = sweep.kpiDeg(iRide);
diag.scrubRadiusMm = scrubRide;
diag.casterDeg = casterRide;
diag.kpiDeg = kpiRide;
scoreScrub  = safeBandScore(scrubRide, mean(T.scrub_mm), diff(T.scrub_mm)/2, 15);       % |scrub| soft band
scoreCaster = safeBandScore(casterRide, mean(T.caster_deg), diff(T.caster_deg)/2, 3);    % soft band
scoreKPI    = safeBandScore(kpiRide, mean(T.kpi_deg), diff(T.kpi_deg)/2, 4);             % soft band
% ---- Mechanical trail (mm, + = contact patch behind the kingpin ground point)
% Front: the steering's self-centring at small slip angles (the lap sim
% cannot value it); band 10-20 mm, and > 0 is a hard constraint in the
% optimizers. Rear: reported only. (Added 8 Oct 2026 with the rebuilt
% FSAE_Suspension_Sim's targets.)
trailRide = sweep.casterTrail(iRide);
diag.trailMm = trailRide; scoreTrail = 0;
if strcmpi(corner, 'front') && isfield(T, 'trail_mm')
    scoreTrail = safeBandScore(trailRide, mean(T.trail_mm), diff(T.trail_mm)/2, 5);
end
% ---- Buildability: kingpin length, apex angles, pivot inclination, heave
% camber, ground clearance (hard margins), rim packaging and pickup
% standoff (soft) - kinematics/metrics/computeLinkageGeometry.m
scoreRim = 0; scoreStandoff = 0; hardMargins = []; hardNames = {}; linkage = struct();
if isfield(opts, 'hp') && ~isempty(opts.hp) && isfield(vp, 'rimRadiusMm')
    linkage = computeLinkageGeometry(opts.hp, vp, sweep);
    scoreRim = linkage.scoreRim; scoreStandoff = linkage.scoreStandoff;
    hardMargins = linkage.margins; hardNames = linkage.marginNames;
    if strcmpi(corner, 'front'), hardMargins(end+1) = -trailRide / 5; hardNames{end+1} = 'front trail > 0'; end
end
diag.linkage = linkage; diag.hardMargins = hardMargins; diag.hardMarginNames = hardNames;
diag.scoreTrail = scoreTrail; diag.scoreRim = scoreRim; diag.scoreStandoff = scoreStandoff;

% ---- Roll-balance term (LTS-sourced) --------------------------------------
% Computed the SAME way main/runDesignAnalysis.m Section 1 does (wheel
% rate = spring rate * installRatio, then metrics/computeRollStiffness.m),
% using THIS corner's candidate motion ratio and the OTHER corner's
% held-fixed baseline motion ratio (opts.oppositeMotionRatio), held to the
% target FSAE_LTS itself validated with a real lap-time sweep, not
% invented here: claude/FSAE_LTS_status.md's demo_LLTD_sweep finding -
% Skidpad lap time bottoms out at LLTD_front (front roll-stiffness share)
% = 0.50-0.55, right where its own balance_indicator crosses zero.
scoreBalance = 0; pctFrontRoll = NaN;
if isfield(opts, 'oppositeMotionRatio') && ~isnan(opts.oppositeMotionRatio) && ~isnan(mrRide)
    installThis = mrRide^2;
    installOther = opts.oppositeMotionRatio^2;
    if strcmpi(corner, 'front')
        wheelRateF = vp.springRateFront * installThis;
        wheelRateR = vp.springRateRear  * installOther;
    else
        wheelRateF = vp.springRateFront * installOther;
        wheelRateR = vp.springRateRear  * installThis;
    end
    [~, ~, pctFrontRoll] = computeRollStiffness(vp, wheelRateF, wheelRateR);
    targetPct = T.rollShareFront_pct;   % LTS-validated band, RE-DERIVED 2026-09-27 for THIS
    % chassis (WB1535/trackF1220/trackR1180) - superseding the older [50 55]
    % band, which came from FSAE_LTS's demo_LLTD_sweep.m run on its generic
    % default vehicle (WB1520/trackF1200/trackR1180). Re-running the same
    % sweep method with THIS chassis's real wheelbase/track baked into
    % build_vehicle() (both Skidpad and an Autocross example track agreed)
    % found the lap-time optimum sits at LLTD_front=0.56, not 0.50-0.55 -
    % close, but a real, chassis-specific shift. See claude/fsae-suspension-simulator.md Round 9e.
    pctMid = mean(targetPct); pctHalfWidth = diff(targetPct)/2;
    scoreBalance = max(0, (abs(pctFrontRoll - pctMid) - pctHalfWidth) / pctHalfWidth)^2;
end
diag.pctFrontRoll = pctFrontRoll;

% ---- Anti-dive (front) / anti-squat (rear) (Round 9d, 2026-09-27) --------
% Added at the team's explicit request: anti-dive 20-30%, anti-squat
% 15-25% are REAL targets now, not deferred - this only produces a
% non-zero result if opts.hp's upper/lower axisDir have a real side-view
% (X-Z) tilt (see config/hardpointFreeVariablesAntiGeo.m's header - with
% every wishbone axis parallel to X, as this project's baseline geometry
% shipped, computeAntiGeometry.m correctly reports ~0% always, which is a
% property of flat wishbones, not a solver bug - see ASSUMPTIONS.md).
% opts.hp is OPTIONAL: omitting it (as every pre-Round-9d caller does)
% skips this term entirely (scoreAntiGeo=0), so this is fully backward
% compatible with main/optimizeHardpoints.m / the plain
% main/fastCornerOptimize.m and every existing test.
scoreAntiGeo = 0; antiPct = NaN;
if isfield(opts, 'hp') && ~isempty(opts.hp) && isfield(sweep, 'pose') && numel(sweep.pose) >= iRide && ~isempty(sweep.pose{iRide})
    if strcmpi(corner, 'front')
        antiPct = computeAntiGeometry(opts.hp, sweep.pose{iRide}, vp, 'antiDiveFront');
        targetAnti = T.anti_pct;
    else
        antiPct = computeAntiGeometry(opts.hp, sweep.pose{iRide}, vp, 'antiSquatRear');
        targetAnti = T.anti_pct;
    end
    if isnan(antiPct)
        scoreAntiGeo = 10;
    else
        antiMid = mean(targetAnti); antiHalfWidth = diff(targetAnti)/2;
        scoreAntiGeo = max(0, (abs(antiPct - antiMid) - antiHalfWidth) / antiHalfWidth)^2;
    end
end
diag.antiGeoPct = antiPct; diag.scoreAntiGeo = scoreAntiGeo;

% ---- Bump steer (toe change per mm of travel) - ADDED 2026-09-29 (Phase 3) --
% The Phase 2 transient model showed the v6 front at -0.14 deg/mm (toe-in in
% bump) and the rear at +0.05 deg/mm: together -2 deg/g of roll oversteer
% and a ~20 m/s critical speed. The tie-rod points had never been scored.
% Scored as the worst |slope| over +-25 mm of travel (not just at ride) so a
% curved toe line cannot hide behind a flat point at ride.
bumpSteer = bumpSteerWorst(sweep.wheelTravel, sweep.toeDeg, 25);
diag.bumpSteerDegPerMm = bumpSteer;
if isnan(bumpSteer), scoreBumpSteer = 10;
else, scoreBumpSteer = (max(0, abs(bumpSteer) - T.bumpSteerMax_degPerMm) / T.bumpSteerMax_degPerMm)^2; end
diag.scoreBumpSteer = scoreBumpSteer;

% ---- Steer authority (front only): OUTER-wheel steer at full rack travel --
% D.11.1.1.d hairpins (9 m outside diameter) need ~20.5 deg on the outer
% wheel (+1 deg slip margin, rules/hairpinSteerNeed.m); the v6 rack gave 8.5.
% The left wheel is solved at rack = [-full -half 0 +half +full] (marched out
% from 0); toe-IN relative to rack 0 is the left wheel being the OUTER wheel,
% toe-OUT the inner wheel (2026-10-05 review fix: it used to report
% max|toe|, i.e. the INNER wheel, which pro-Ackermann inflates). The hard
% constraint needs BOTH full-lock solves to converge; the soft score still
% uses the best converged position so the optimizer sees a slope.
scoreSteer = 0; outerDeg = NaN; innerDeg = NaN; rackUsed = NaN; rackNeeded = NaN; fullLockOk = false;
if strcmpi(corner, 'front') && isfield(opts, 'hp') && ~isempty(opts.hp) && isfield(vp, 'steeringRackTravelMm') && vp.steeringRackTravelMm > 0
    try
        dHp = deriveCornerGeometry(opts.hp);
        half = vp.steeringRackTravelMm / 2;
        rk = [-half, -half/2, 0, half/2, half];
        gS = runSteerBumpGrid(opts.hp, dHp, 0, rk);
        ok = gS.converged(:).'; toe = gS.toeDeg(:).';
        if ok(3), toe0 = toe(3); else, toe0 = 0; end
        rel = toe - toe0;
        fullLockOk = ok(1) && ok(5);
        if fullLockOk
            outerDeg = max(-rel([1 5])); innerDeg = max(rel([1 5])); rackUsed = 2 * half;
            % secant through the half- and full-lock outer angles -> rack travel for the target
            oHalf = max(-rel([2 4]));
            if all(ok([2 4])) && outerDeg > oHalf + 1e-3
                rackNeeded = 2 * (half + (T.maxSteerOuterMin_deg - outerDeg) * (half / 2) / (outerDeg - oHalf));
            else
                rackNeeded = rackUsed * T.maxSteerOuterMin_deg / max(outerDeg, 1e-3);
            end
            scoreSteer = (max(0, T.maxSteerOuterMin_deg - outerDeg) / 5)^2;
        elseif all(ok([2 4]))
            oHalf = max(-rel([2 4])); rackUsed = half;                       % half lock only
            rackNeeded = rackUsed * T.maxSteerOuterMin_deg / max(oHalf, 1e-3);
            scoreSteer = (max(0, T.maxSteerOuterMin_deg - oHalf) / 5)^2 + 2;   % full lock not reachable
        else
            scoreSteer = 10;
        end
    catch
        scoreSteer = 10;
    end
end
diag.rackTravelUsed_mm = rackUsed; diag.rackTravelForTarget_mm = rackNeeded; diag.steerFullLockConverged = fullLockOk;
diag.maxSteerOuterDeg = outerDeg; diag.maxSteerInnerDeg = innerDeg; diag.scoreSteer = scoreSteer;
% ---- Ackermann at full lock (front only): the steer-authority constraint
% is on the OUTER wheel, so without this term the swarm buys outer angle
% with anti-Ackermann (first run with the outer definition: outer 23.9,
% inner 20.9 deg). Percent Ackermann = (inner - outer) / (inner_ideal -
% outer), inner_ideal from the outer angle, wheelbase and track; band
% T.ackermannPct_fullLock (default 20..100 %) ----
scoreAckermann = 0; ackPct = NaN;
if strcmpi(corner, 'front') && isfinite(outerDeg) && isfinite(innerDeg) && outerDeg > 1 && all(isfield(vp, {'wheelbase', 'trackFront'}))
    L = vp.wheelbase; t = vp.trackFront;
    innerIdeal = atand(L / max(L / tand(outerDeg) - t, 1));
    ackPct = 100 * (innerDeg - outerDeg) / max(innerIdeal - outerDeg, 1e-3);
    band = getfield_or(T, 'ackermannPct_fullLock', [20 100]);
    scoreAckermann = (max(0, band(1) - ackPct) / 20)^2 + (max(0, ackPct - band(2)) / 20)^2;
end
diag.ackermannPct_fullLock = ackPct; diag.scoreAckermann = scoreAckermann;

diag.scoreCamber = scoreCamber; diag.scoreRC = scoreRC; diag.scoreRCMigration = scoreRCMigration;
diag.scoreMR = scoreMR; diag.scoreProgressivity = scoreProgressivity; diag.scoreScrub = scoreScrub;
diag.scoreCaster = scoreCaster; diag.scoreKPI = scoreKPI; diag.scoreBalance = scoreBalance;

cost = w.camber*scoreCamber + w.rc*scoreRC + w.rcMigration*scoreRCMigration + ...
       w.motionRatio*scoreMR + w.progressivity*scoreProgressivity + ...
       w.scrub*scoreScrub + w.caster*scoreCaster + w.kpi*scoreKPI + ...
       w.balance*scoreBalance + w.antiGeo*scoreAntiGeo + ...
       w.bumpSteer*scoreBumpSteer + w.steer*scoreSteer + w.ackermann*scoreAckermann + ...
       w.trail*scoreTrail + w.rim*scoreRim + w.standoff*scoreStandoff;
diag.cost = cost;
end

function bs = bumpSteerWorst(travel, toe, rangeMm)
% worst toe slope [deg/mm] within +-rangeMm of ride (linear fit over a
% 3-point window at each node)
valid = ~isnan(travel) & ~isnan(toe) & abs(travel) <= rangeMm;
t = travel(valid); y = toe(valid);
if numel(t) < 3, bs = NaN; return, end
[t, order] = sort(t); y = y(order);
sl = (y(3:end) - y(1:end-2)) ./ (t(3:end) - t(1:end-2));
[~, i] = max(abs(sl)); bs = sl(i);
end

function w = defaultWeights()
% Reweighted 2026-09-27 (Round 9c): a fast, single-stage new-chassis pass
% (fastCornerOptimize.m) landed motion ratio magnitude far outside its own
% 0.9-1.3 target band (0.10 front / 0.37 rear vs. ~1.1) at the old
% motionRatio=1.0 weight, which as a direct side effect wrecked the
% LTS-sourced roll-balance term too (wheel rate scales with motionRatio^2,
% so a >3x MR mismatch between axles pushed nearly all roll stiffness onto
% one axle - front roll share came out at ~6% vs. the 50-55% target).
% motionRatio and balance are the two terms most directly tied to actual
% event performance (skidpad/autocross/endurance lateral grip and
% balance, per FSAE_LTS's own lap-time-validated finding for balance) -
% raised both, plus a smaller bump to rcMigration/caster which also came
% out far outside their bands. camber/rc/progressivity/scrub/kpi/ackermann
% left unchanged.
w = struct('camber', 1.0, 'rc', 1.0, 'rcMigration', 0.8, 'motionRatio', 2.5, ...
    'progressivity', 0.5, 'scrub', 0.5, 'caster', 0.5, 'kpi', 0.3, 'balance', 2.0, ...
    'ackermann', 1.0, 'antiGeo', 1.5, 'bumpSteer', 3.0, 'steer', 2.0, ...
    'trail', 1.0, 'rim', 1.0, 'standoff', 0.5);
% trail / rim / standoff added 8 Oct 2026 (the rebuilt FSAE_Suspension_Sim's
% targets); kingpin length, apex angle, pivot inclination, heave camber and
% ground clearance are HARD margins (diag.hardMargins) used by the optimizers.
% bumpSteer / steer added 2026-09-29 (Phase 3): the transient model showed
% both dominate the car's balance and controllability (see docs/CHANGELOG.md).
end

function sc = safeBandScore(val, centre, halfWidth, tol)
if isnan(val)
    sc = 10;
else
    sc = (max(0, abs(val - centre) - halfWidth) / tol)^2;
end
end

function s = localSlope(x, y, iRef)
% central-difference slope of y(x) at/near index iRef, NaN-safe the same
% way metrics/computeMotionRatios.m is (falls back to one-sided at a
% boundary, NaN only if no valid neighbour exists at all).
valid = ~isnan(x) & ~isnan(y);
n = numel(x);
hasPrev = iRef > 1 && valid(iRef-1);
hasNext = iRef < n && valid(iRef+1);
if hasPrev && hasNext
    s = (y(iRef+1) - y(iRef-1)) / (x(iRef+1) - x(iRef-1));
elseif hasNext
    s = (y(iRef+1) - y(iRef)) / (x(iRef+1) - x(iRef));
elseif hasPrev
    s = (y(iRef) - y(iRef-1)) / (x(iRef) - x(iRef-1));
else
    s = NaN;
end
end

function idx = findClosestLocal(vec, val)
[~, idx] = min(abs(vec - val));
end
