function [carOut, result] = optimizeCorner(car, corner, opts)
%OPTIMIZECORNER The suite's ONE entry point for the corner-hardpoint optimizer.
%
%   [carOut, result] = optimizeCorner(car, 'front')
%   [carOut, result] = optimizeCorner(car, 'rear', opts)
%
% Searches the chosen corner's linkage points (every hardpoint except the
% wheel centre - wheelbase/track are FIXED team inputs, Round 9g) against
% metrics/computeCornerDesignTargets.m's objective (roll balance sourced
% from the lap-time sweeps, plus kinematic target bands) subject to the hard
% constraints (V.3.1.1 usable travel and damper direction, side-impact
% keep-out, tyre/link packaging clearance, sweep convergence). The other
% axle is held at the car's current geometry.
%
% Replaces the four former entry points (optimizeHardpoints.m,
% fastCornerOptimize.m, fastCornerOptimizeAntiGeo.m, runHardpointOptimizer.m)
% - the first three now live in opt/private/ as implementations selected by
% opts.method / opts.freeAxisTilt, so there is one calling convention.
%
%   opts (all optional):
%     .method          'pso' (default; particleswarm only, predictable cost)
%                      | 'pso+patternsearch' (adds a patternsearch polish with
%                      true nonlinear constraints - slower, can take minutes)
%                      | 'ranked' (8 Oct 2026: the lexicographic optimizer of
%                      the rebuilt FSAE_Suspension_Sim, opt/optimizeCornerRanked.m
%                      - from a generic seed, every target in order of the
%                      points it is worth, hard buildability constraints;
%                      opts.ranked passes its options, e.g. .nStarts; the
%                      box / swarm options below do not apply)
%     .freeAxisTilt    true (default) also frees the two wishbone chassis-axis
%                      tilt angles (needed for anti-dive/anti-squat targets)
%     .boundMm         box half-width around the seed, mm (default 30)
%     .tieBoundMm      box half-width for the two tie-rod points, mm (default
%                      120: bump steer is cured by moving the tie-rod inner
%                      point onto the wishbone plane, ~100 mm on the v6 car)
%     .tiltBoundDeg    axis-tilt half-range, deg (default 6)
%     .swarmSize       particleswarm swarm size (default 20)
%     .swarmIters      particleswarm iterations (default 15)
%     .penaltyWeight   constraint penalty weight (default 200)
%     .checkPackaging  tyre/link clearance as a hard constraint (default true)
%     .pkgThetaLvec    packaging grid, bump (default linspace(-25,25,9))
%     .pkgRackRange    packaging grid, rack (default linspace(-15,15,5))
%     .pkgClearanceMarginMm   required centreline-to-tyre margin (default 5)
%     .thetaLvec       search sweep (default linspace(-25,25,51))
%     .seedHp          hardpoint struct to start from (default: the car's own corner)
%     .fixed           "hold these, optimize the rest" (16 Oct 2026): cellstr of
%                      hardpoint names ('tie.inner0', 'upper.axisPoint', one
%                      coordinate 'tie.inner0(3)', 'front:' / 'rear:' prefix),
%                      'upper.axisTilt' / 'lower.axisTilt', or ranked names -
%                      held at the CAR's values in every method (opt/fixedSpec.m)
%     .rng             random seed (default: none)
%     .progress        function handle progress(msg) (for the app)
%
%   carOut  the car with the optimized corner installed (and car.derived cleared
%           so the next carDerive re-solves)
%   result  .hp (optimized corner), .x, .cost, .diag (computeCornerDesignTargets
%           diagnostics), .rules (suite checkRules on carOut), .opts (as used),
%           .time_s
if nargin < 1 || isempty(car), car = carDefault(); end
if nargin < 3 || isempty(opts), opts = struct(); end
corner = validatestring(corner, {'front', 'rear'});
o = struct('method', 'pso', 'freeAxisTilt', true, 'boundMm', 30, 'tieBoundMm', 120, 'tiltBoundDeg', 6, ...
    'swarmSize', 20, 'swarmIters', 15, 'penaltyWeight', 200, 'checkPackaging', true, ...
    'pkgThetaLvec', linspace(-25, 25, 9), 'pkgRackRange', linspace(-15, 15, 5), ...
    'pkgClearanceMarginMm', 5, 'thetaLvec', linspace(-25, 25, 51), 'seedHp', [], 'rng', [], ...
    'progress', @(msg) []);
fn = fieldnames(opts);
for k = 1:numel(fn), o.(fn{k}) = opts.(fn{k}); end
if ~isempty(o.rng), rng(o.rng); end

[hpF, hpR] = carHardpoints(car);
vp = carToVp(car);
% opts.rackTravelMm: evaluate the steer-authority term / constraint at a
% different lock-to-lock rack travel than car.steering.rackTravel_mm (what
% would this corner need?) - the diag reports rackTravelForTarget_mm either way
if isfield(o, 'rackTravelMm') && ~isempty(o.rackTravelMm), vp.steeringRackTravelMm = o.rackTravelMm; end
if strcmp(corner, 'front'), hpBase = hpF; hpOpp = hpR; else, hpBase = hpR; hpOpp = hpF; end
if ~isempty(o.seedHp), hpBase = o.seedHp; end

t0 = tic;
bound = struct('default', o.boundMm, 'tie', o.tieBoundMm, 'fixed', fixedSpec(getfield_or(o, 'fixed', {}), car));   % per-point boxes (opt/hardpointFreeVariables.m) + held points
if strcmp(o.method, 'ranked')
    o.progress(sprintf('Optimizing %s corner (ranked / lexicographic, generic seed)', corner));
else
    o.progress(sprintf('Optimizing %s corner (%s, tilt %d, swarm %d x %d, box %d / tie %d mm)', corner, o.method, o.freeAxisTilt, o.swarmSize, o.swarmIters, o.boundMm, o.tieBoundMm));
end
switch o.method
    case 'pso'
        if o.freeAxisTilt
            [hpOut, x, f, diag] = fastCornerOptimizeAntiGeo(hpBase, hpOpp, vp, corner, o.thetaLvec, bound, ...
                o.tiltBoundDeg, o.swarmSize, o.swarmIters, o.penaltyWeight, o.checkPackaging, ...
                o.pkgThetaLvec, o.pkgRackRange, o.pkgClearanceMarginMm);
        else
            [hpOut, x, f, diag] = fastCornerOptimize(hpBase, hpOpp, vp, corner, o.thetaLvec, bound, ...
                o.swarmSize, o.swarmIters, o.penaltyWeight, o.checkPackaging, ...
                o.pkgThetaLvec, o.pkgRackRange, o.pkgClearanceMarginMm);
        end
    case 'pso+patternsearch'
        oh = struct('boundMm', bound, 'thetaLvec', o.thetaLvec, 'swarmSize', o.swarmSize, ...
            'swarmIters', o.swarmIters, 'checkPackagingClearance', o.checkPackaging);
        oh.pkgThetaLvec = o.pkgThetaLvec; oh.pkgRackRange = o.pkgRackRange; oh.pkgClearanceMarginMm = o.pkgClearanceMarginMm;
        [hpOut, ~, res] = optimizeHardpoints(hpBase, hpOpp, vp, corner, oh);
        x = res.xOpt; f = res.finalEval.cost; diag = res.finalEval.diag;
    case 'ranked'
        ro = getfield_or(o, 'ranked', struct());
        ro.progress = o.progress;
        ro.fixed = bound.fixed;
        if ~isempty(o.seedHp), ro.seed = 'car'; carSeed = car; if strcmp(corner, 'front'), carSeed.geometry.hpFront = o.seedHp; else, carSeed.geometry.hpRear = o.seedHp; end, else, carSeed = car; end
        [hpOut, ranked] = optimizeCornerRanked(carSeed, corner, ro);
        % score the answer with the suite's own objective too, so the two
        % optimizers are compared on the same diagnostics
        dOut = deriveCornerGeometry(hpOut);
        % the ranked design is only asked to assemble over the DESIGN travel
        % (car.design.travelDesign_mm), not the suite's +-25 deg of lower-arm
        % rotation: score it on the sweep that spans that travel (14 Oct 2026)
        thRanked = rankedSweepRange(hpOut, dOut, vp, o.thetaLvec);
        sweepOut = runCornerSweep(hpOut, dOut, thRanked, 0);
        dOpp = deriveCornerGeometry(hpOpp); sweepOpp = runCornerSweep(hpOpp, dOpp, o.thetaLvec, 0);
        [~, iR] = min(abs(sweepOpp.thetaL));
        [f, diag] = computeCornerDesignTargets(sweepOut, corner, vp, struct('oppositeMotionRatio', sweepOpp.motionRatio(iR), 'hp', hpOut));
        diag.constraintsOk = ranked.feasible;
        diag.constraints = ranked.gMax;
        x = [];
    otherwise
        error('optimizeCorner:method', 'opts.method must be ''pso'', ''pso+patternsearch'' or ''ranked''.');
end

carOut = car;
if strcmp(corner, 'front'), carOut.geometry.hpFront = hpOut; else, carOut.geometry.hpRear = hpOut; end
if isfield(carOut, 'derived'), carOut = rmfield(carOut, 'derived'); end
carOut = carDerive(carOut);
result = struct('corner', corner, 'hp', hpOut, 'x', x, 'cost', f, 'diag', diag, ...
    'rules', checkRules(carOut), 'opts', o, 'time_s', toc(t0));
if strcmp(o.method, 'ranked'), result.ranked = ranked; end
% the optimizer's own hard constraints (packaging, stroke, travel, steer
% authority on the front) at the answer - a penalty method can trade them
% away; optimizeCar only applies a geometry with constraintsOk (2026-10-05)
result.constraintsOk = getfield_or(diag, 'constraintsOk', true);
result.constraintMargins = getfield_or(diag, 'constraints', []);
if result.rules.allPass, rs = 'PASS'; else, rs = 'FAIL'; end
if ~result.constraintsOk, rs = [rs ', CONSTRAINTS VIOLATED (max margin ' sprintf('%.2f', max(result.constraintMargins)) ')']; end
o.progress(sprintf('%s corner done in %.0f s: cost %.3f, rules %s', corner, result.time_s, f, rs));
end

function th = rankedSweepRange(hp, d, vp, thetaLvec)
% the lower-arm angles that span the design travel (plus 5 mm), found from a
% coarse sweep; falls back to the given vector when nothing converges
probe = runCornerSweep(hp, d, linspace(min(thetaLvec), max(thetaLvec), 41), 0);
ok = probe.converged & isfinite(probe.wheelTravel);
if nnz(ok) < 5, th = thetaLvec; return, end
tr = getfield_or(vp, 'travelDesignMm', [-30 30]) + [-5 5];
t = probe.wheelTravel(ok); a = probe.thetaL(ok);
[t, i] = sort(t); a = a(i);
lo = interp1(t, a, max(tr(1), min(t)), 'linear'); hi = interp1(t, a, min(tr(2), max(t)), 'linear');
th = linspace(min(lo, hi), max(lo, hi), numel(thetaLvec));
end
