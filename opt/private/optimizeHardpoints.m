function [hpOut, vpOut, result] = optimizeHardpoints(hpBase, hpOpposite, vp, corner, opts)
%OPTIMIZEHARDPOINTS Automated corner-hardpoint optimizer: given a baseline
%   corner (hpBase) and the OTHER axle's baseline hardpoints (hpOpposite,
%   held fixed - see below), searches all of hpBase's linkage points
%   EXCEPT the wheel centre (config/hardpointFreeVariables.m) for a corner
%   design that best satisfies metrics/computeCornerDesignTargets.m's
%   "LTS-informed balanced defaults" objective, subject to real hard
%   constraints (FSAE rules gate, tyre/link packaging clearance, chassis
%   Side-Impact keep-out, and clean convergence across the design travel
%   window) - see metrics/checkRulesGate.m, computePackagingClearance.m,
%   computeChassisPackaging.m.
%
%   This exists to answer the team's own framing directly (2026-09-27):
%   "I don't want to have to run iterative instances of the sim to get the
%   suspension I want" - this function IS that iteration, done
%   automatically by MATLAB's Optimization/Global Optimization Toolboxes
%   (both confirmed installed) instead of by hand.
%
%   SCOPE (team's own choices, 2026-09-27 scoping):
%     Free variables : every corner hardpoint except hp.wheel.center0 (see
%                       config/hardpointFreeVariables.m for the exact list
%                       and why a few other fields are excluded too).
%     Front/rear      : optimized SEPARATELY, not jointly - this function
%                       optimizes ONE corner at a time; main/
%                       runHardpointOptimizer.m calls it twice, once per
%                       axle. The one place this matters for the objective
%                       (the roll-balance term) is handled by holding the
%                       OTHER axle's CURRENT baseline motion ratio fixed
%                       while scoring this one - see
%                       computeCornerDesignTargets.m's header.
%     Objective       : "LTS-informed balanced defaults" - see
%                       computeCornerDesignTargets.m's header for exactly
%                       what is and is not sourced from the separate
%                       FSAE_LTS project, and why.
%
%   IMPORTANT - what this does NOT touch: vp.wheelbase / vp.trackFront /
%   vp.trackRear are DERIVED from hp.wheel.center0 (config/
%   deriveVehicleGeometry.m) - since wheel.center0 is excluded from the
%   free variables by design, this optimizer can never silently change the
%   MACRO chassis placement. That is Level 1 (config/makeChassisCandidate.m
%   / main/compareChassisCandidates.m) - a genuinely separate decision.
%   This optimizer is Level 2 only: the corner's internal linkage shape.
%
%   Inputs:
%     hpBase     - the corner being optimized (config/frontHardpoints() or
%                  rearHardpoints())
%     hpOpposite - the OTHER axle's hardpoints, held fixed this round
%     vp         - vehicleParams()
%     corner     - 'front' | 'rear' (must match hpBase.corner)
%     opts       - optional struct:
%       .boundMm                 - free-variable box half-width, mm (default 30)
%       .thetaLvec               - bump sweep range used DURING search
%                                   (default linspace(-25,25,51) - half the
%                                   resolution of the project's usual
%                                   101-step demo sweep, since this runs
%                                   many times during search; the final
%                                   result is re-solved at full 101-step
%                                   resolution once, at the end)
%       .rackRangeDeg            - Ackermann rack sweep, front only
%                                   (default 0:5:30)
%       .checkPackagingClearance - true/false, run the (expensive) steer x
%                                   bump grid clearance check as a hard
%                                   constraint every iterate (default true;
%                                   set false for a faster, less-complete
%                                   search)
%       .pkgThetaLvec/.pkgRackRange/.pkgClearanceMarginMm - grid resolution
%                                   and required clearance margin for that check
%       .swarmSize/.swarmIters/.patternMaxIter - optimizer budget knobs
%       .weights                 - passed through to computeCornerDesignTargets.m
%
%   Returns hpOut (the optimized corner hardpoints), vpOut (vehicleParams
%   with wheelbase/track* honestly re-derived from the pair - unaffected
%   in practice since wheel.center0 never moves), and result (full
%   diagnostic struct: x0/xOpt, the particleswarm/patternsearch
%   exitflags/outputs, final sweep, final diag, and constraint margins).
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));

if nargin < 5, opts = struct(); end
opts = fillDefaults(opts);

if ~strcmpi(hpBase.corner, corner)
    error('optimizeHardpoints:cornerMismatch', ...
        'hpBase.corner (''%s'') does not match the requested corner (''%s'').', hpBase.corner, corner);
end

[x0, lb, ub, fieldPaths] = hardpointFreeVariables(hpBase, opts.boundMm);
nVars = numel(x0);
nConstraints = 4 + double(opts.checkPackagingClearance);

fprintf('=== Hardpoint optimizer: %s corner ===\n', corner);
fprintf(['Free variables: every linkage hardpoint except the wheel centre.\n' ...
    'Objective: LTS-informed balanced defaults - see\n' ...
    'metrics/computeCornerDesignTargets.m''s header for the full sourcing.\n' ...
    'Hard constraints: FSAE rules gate, tyre/link packaging clearance,\n' ...
    'chassis Side-Impact keep-out, clean convergence across the sweep.\n']);
fprintf('  %d hardpoints, %d design variables, +/-%.0f mm search box per axis, %d hard constraints.\n', ...
    numel(fieldPaths), nVars, mean(ub-lb)/2, nConstraints);

% Opposite axle's baseline sweep, solved ONCE - held fixed this round (see
% header: front/rear optimized separately, not jointly).
dOpp = deriveCornerGeometry(hpOpposite);
sweepOppBase = runCornerSweep(hpOpposite, dOpp, opts.thetaLvec, 0);
iRideOpp = findClosestLocal(sweepOppBase.thetaL, 0);
oppositeMR = sweepOppBase.motionRatio(iRideOpp);

% Cache: both the objective and nonlcon handles need the SAME candidate
% sweep every iterate - MATLAB's optimizers call them separately, so
% without this every iterate would solve the corner kinematics twice.
% Nested functions share this function's workspace, so a plain shared
% variable pair is enough (no persistent/global needed).
cacheX = []; cacheEval = [];

    function ev = evaluate(x)
        if ~isempty(cacheX) && isequal(x, cacheX)
            ev = cacheEval; return;
        end
        hpCand = applyFreeVariables(hpBase, fieldPaths, x);
        dCand = deriveCornerGeometry(hpCand);
        sweepCand = runCornerSweep(hpCand, dCand, opts.thetaLvec, 0);
        [cost, diag] = computeCornerDesignTargets(sweepCand, corner, vp, ...
            struct('oppositeMotionRatio', oppositeMR, 'weights', opts.weights, 'hp', hpCand));

        ackTerm = 0; pctAckermann = NaN;
        if strcmpi(corner, 'front') && diag.feasible
            hpCandR = mirrorHardpoints(hpCand);
            dCandR = deriveCornerGeometry(hpCandR);
            ack = computeAckermannSweep(hpCand, hpCandR, dCand, dCandR, vp, opts.rackRangeDeg);
            validAck = ack.converged & isfinite(ack.pctAckermann);
            if any(validAck)
                pctAckermann = mean(ack.pctAckermann(validAck));
                ackTerm = ((pctAckermann - 100) / 20)^2;   % target ~100%, +/-20% soft band
                cost = cost + opts.weights.ackermann * ackTerm;
            end
        end
        diag.pctAckermann = pctAckermann;
        diag.ackermannTerm = ackTerm;

        % --- hard-constraint margins (c <= 0 = feasible), fixed length
        %     (nConstraints) whether or not the candidate is feasible, so
        %     the optimizers always see a consistent constraint vector ---
        if diag.feasible
            cVec = [];
            iRideC = findClosestLocal(sweepCand.thetaL, 0);
            shock = computeShockStrokeUsage(sweepCand.damperLength, vp.shockStrokeMax, sweepCand.wheelTravel, vp);
            cVec(end+1) = 50 - shock.usableTotalMm;                 %#ok<AGROW> V.3.1.1 usable travel >= 50mm
            cVec(end+1) = sweepCand.motionRatio(iRideC) + 0.01;     %#ok<AGROW> must compress in bump (MR < 0)

            if strcmpi(corner, 'front')
                hpF = hpCand; hpR = hpOpposite;
            else
                hpF = hpOpposite; hpR = hpCand;
            end
            chassisPkg = computeChassisPackaging(hpF, hpR, vp);
            cVec(end+1) = -chassisPkg.worstClearanceMm;   %#ok<AGROW> must clear the SIS keep-out zone

            if opts.checkPackagingClearance
                travelWin = [-shock.usableDroopMm, shock.usableBumpMm];
                if strcmpi(corner, 'front')
                    grid = runSteerBumpGrid(hpCand, dCand, opts.pkgThetaLvec, opts.pkgRackRange);
                else
                    grid = runSteerBumpGrid(hpCand, dCand, opts.pkgThetaLvec, 0);
                end
                pkgClr = computePackagingClearance(hpCand, grid, travelWin);
                cVec(end+1) = opts.pkgClearanceMarginMm - pkgClr.minClearanceMm; %#ok<AGROW>
                diag.minLinkClearanceMm = pkgClr.minClearanceMm;
            end
            cVec(end+1) = 0.90 - diag.fracConverged; %#ok<AGROW>
        else
            % Non-converged candidates are already penalised heavily in
            % cost; report them as maximally infeasible too so
            % patternsearch (which judges feasibility from nonlcon, not
            % the cost) steers away from them as well.
            cVec = 1e3 * ones(1, nConstraints);
        end

        ev = struct('cost', cost, 'diag', diag, 'c', cVec, 'hp', hpCand, 'sweep', sweepCand);
        cacheX = x; cacheEval = ev;
    end

    function f = objectiveFcn(x)
        ev = evaluate(x);
        f = ev.cost;
    end
    function [c, ceq] = nonlconFcn(x)
        ev = evaluate(x);
        c = ev.c;
        ceq = [];
    end
    function cv = nonlconAsVec(x)
        [c, ~] = nonlconFcn(x);
        cv = c;
    end

% ---- Stage 1: particleswarm (global, derivative-free) ---------------------
% patternsearch alone can stall in a poor local basin on a search space
% this nonlinear (every evaluation is a continuation root-find, not a
% smooth closed-form function) - particleswarm explores broadly first
% using a PENALTY method for the same constraints (particleswarm has no
% native nonlcon support), then patternsearch below polishes the winner
% with the constraints enforced properly.
fprintf('\n-- Stage 1: particleswarm (global search, %d particles x %d iterations) --\n', ...
    opts.swarmSize, opts.swarmIters);
penaltyWeight = 1e4;
penalizedObj = @(x) objectiveFcn(x) + penaltyWeight * sum(max(nonlconAsVec(x), 0).^2);
% held coordinates (opts.fixed, 16 Oct 2026): dropped from the search vector
mask = false(size(x0));
if isstruct(opts.boundMm) && isfield(opts.boundMm, 'fixed'), mask = fixedMask(opts.boundMm.fixed, corner, fieldPaths, 3); end
[xr0, lbr, ubr, expand] = reduceFixed(x0, lb, ub, mask);
nFree = numel(xr0);
swarmOpts = optimoptions('particleswarm', 'SwarmSize', opts.swarmSize, ...
    'MaxIterations', opts.swarmIters, 'Display', 'iter', 'UseParallel', false);
initSwarm = repmat(xr0, opts.swarmSize, 1) + (rand(opts.swarmSize, nFree)*2-1) .* ((ubr-lbr)*0.25);
initSwarm(1, :) = xr0;   % seed one particle at the current baseline
initSwarm = min(max(initSwarm, lbr), ubr);
swarmOpts.InitialSwarmMatrix = initSwarm;
if nFree == 0
    xSwarm = xr0; exitSwarm = 0; outSwarm = struct('message', 'every variable held');
else
    [xSwarm, ~, exitSwarm, outSwarm] = particleswarm(@(v) penalizedObj(expand(v)), nFree, lbr, ubr, swarmOpts);
end

% ---- Stage 2: patternsearch (local polish, real nonlinear constraints) ----
fprintf('\n-- Stage 2: patternsearch (constrained local polish from Stage 1''s result) --\n');
psOpts = optimoptions('patternsearch', 'Display', 'iter', ...
    'MaxIterations', opts.patternMaxIter, 'UseCompletePoll', true);
if nFree == 0
    xOpt = expand(xSwarm); fOpt = objectiveFcn(xOpt); exitPattern = 0; outPattern = struct('message', 'every variable held');
else
    [xr, fOpt, exitPattern, outPattern] = patternsearch(@(v) objectiveFcn(expand(v)), xSwarm, [], [], [], [], lbr, ubr, @(v) nonlconFcn(expand(v)), psOpts);
    xOpt = expand(xr);
end

finalEval = evaluate(xOpt);
hpOut = finalEval.hp;
finalSweep = runCornerSweep(hpOut, deriveCornerGeometry(hpOut), linspace(-25, 25, 101), 0);   % full-resolution report sweep

vpOut = vp;
if strcmpi(corner, 'front')
    geo = deriveVehicleGeometry(hpOut, hpOpposite);
else
    geo = deriveVehicleGeometry(hpOpposite, hpOut);
end
vpOut.wheelbase = geo.wheelbase; vpOut.trackFront = geo.trackFront; vpOut.trackRear = geo.trackRear;
vpOut.wheelbaseBallJoint = geo.wheelbaseBallJointMm;

result = struct();
result.corner = corner; result.fieldPaths = fieldPaths;
result.x0 = x0; result.xOpt = xOpt; result.lb = lb; result.ub = ub;
result.swarm = struct('x', xSwarm, 'exitflag', exitSwarm, 'output', outSwarm);
result.pattern = struct('x', xOpt, 'f', fOpt, 'exitflag', exitPattern, 'output', outPattern);
result.baselineEval = evaluate(x0);
result.finalEval = finalEval;
result.finalSweep = finalSweep;
result.constraintMargins = finalEval.c;   % all should be <= 0 if truly feasible

fprintf('\n=== Result: %s corner ===\n', corner);
fprintf('  Baseline cost: %.4f   Optimized cost: %.4f\n', result.baselineEval.cost, finalEval.cost);
fprintf('  Constraint margins (all must be <= 0 to be truly feasible): %s\n', mat2str(finalEval.c, 4));
printDiagCompare(result.baselineEval.diag, finalEval.diag);

fprintf(['\n  This is a NUMERICAL optimum against the objective/constraints above - it is\n' ...
    '  not automatically manufacturable or a final answer. Sanity-check hpOut against\n' ...
    '  real packaging/CAD before cutting anything, same as any other hardpoint change\n' ...
    '  in this project (see README.md''s "Before you trust any number").\n']);
end

function opts = fillDefaults(opts)
if ~isfield(opts, 'boundMm'), opts.boundMm = 30; end
if ~isfield(opts, 'thetaLvec'), opts.thetaLvec = linspace(-25, 25, 51); end
if ~isfield(opts, 'rackRangeDeg'), opts.rackRangeDeg = 0:5:30; end
if ~isfield(opts, 'checkPackagingClearance'), opts.checkPackagingClearance = true; end
if ~isfield(opts, 'pkgThetaLvec'), opts.pkgThetaLvec = linspace(-25, 25, 7); end
if ~isfield(opts, 'pkgRackRange'), opts.pkgRackRange = linspace(-15, 15, 5); end
if ~isfield(opts, 'pkgClearanceMarginMm'), opts.pkgClearanceMarginMm = 5; end
if ~isfield(opts, 'swarmSize'), opts.swarmSize = 60; end
if ~isfield(opts, 'swarmIters'), opts.swarmIters = 40; end
if ~isfield(opts, 'patternMaxIter'), opts.patternMaxIter = 100; end
if ~isfield(opts, 'weights'), opts.weights = struct(); end
if ~isfield(opts.weights, 'ackermann'), opts.weights.ackermann = 1.0; end
end

function idx = findClosestLocal(vec, val)
[~, idx] = min(abs(vec - val));
end

function printDiagCompare(d0, d1)
fprintf('  %-28s %12s %12s\n', 'Metric', 'Baseline', 'Optimized');
printRow('Camber gain (deg/mm)', d0.camberGainDegPerMm, d1.camberGainDegPerMm);
printRow('RC height (mm)', d0.rcHeightMm, d1.rcHeightMm);
printRow('RC migration (mm)', d0.rcMigrationMm, d1.rcMigrationMm);
printRow('Motion ratio @ ride', d0.motionRatioAtRide, d1.motionRatioAtRide);
printRow('Scrub radius (mm)', d0.scrubRadiusMm, d1.scrubRadiusMm);
printRow('Caster (deg)', d0.casterDeg, d1.casterDeg);
printRow('KPI (deg)', d0.kpiDeg, d1.kpiDeg);
printRow('Front roll-stiffness %', d0.pctFrontRoll, d1.pctFrontRoll);
if isfield(d0, 'pctAckermann')
    printRow('Ackermann %', d0.pctAckermann, d1.pctAckermann);
end
end

function printRow(name, a, b)
fprintf('  %-28s %12.4f %12.4f\n', name, a, b);
end
