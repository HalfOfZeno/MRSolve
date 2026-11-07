function [x, report, history] = lexOptimize(x, lb, ub, evaluate, stages, nStarts, label, progress, opts)
%LEXOPTIMIZE Lexicographic constrained optimisation (ranked targets).
%   evaluate(x) returns [d, g]: a metric struct and hard constraints
%   (feasible when g <= 0). Stage k minimises stageError(d, stages(k))
%   while every earlier stage stays within its achieved error plus its
%   tolerance. Later stages' errors enter with weight 1e-4 to break ties,
%   steering the choice among equally good designs towards ones the later
%   stages can still satisfy; errors are scaled by each tolerance.
%   Each stage runs up to six particle swarms on the penalised problem (the
%   last three twice as wide; a seventh over the whole box when none of
%   them improved the stage), each seeded with the current design and
%   nStarts points around it, polishes each swarm's best with SQP, and
%   stops once the target is met. The current design is kept if nothing
%   feasible improves on it. report holds every stage's value and error at
%   the final design and .held = the level later stages keep it within;
%   history(k) the whole metric struct after stage k (for the convergence
%   chart). stages(k).vars (optional) = indices of x the metric depends on,
%   tried first with a subspace SQP. progress(k, msg) is optional. opts (optional)
%   trims the budget for a smoke test: .swarmSize (default max(60, nStarts)),
%   .swarmIters (80), .maxSwarms (6), .polishEvals (8000).
%   Ported from the rebuilt FSAE_Suspension_Sim (29 Sep 2026) on 8 Oct 2026.
if nargin < 8 || isempty(progress), progress = @(k, msg) []; end
if nargin < 9 || isempty(opts), opts = struct(); end
swarmSize = getfield_or(opts, 'swarmSize', max(60, nStarts));
swarmIters = getfield_or(opts, 'swarmIters', 80);
maxSwarms = getfield_or(opts, 'maxSwarms', 6);
polishEvals = getfield_or(opts, 'polishEvals', 8000);
% 5 Nov 2026: parallel evaluation (opts.useParallel or env SIMSUITE_PARALLEL = 1, and an open pool). Only WHERE the
% evaluations run changes - the swarm members of each iteration and the finite-difference gradient points of each SQP
% step are evaluated on the pool workers; every random number is still drawn on the client in the same order, so the
% iterates (and the result) are the serial ones. Run the solve as a batch job with a 'Pool' (a pool cannot open
% inside a pool worker).
up = getfield_or(opts, 'useParallel', strcmp(getenv('SIMSUITE_PARALLEL'), '1'));
if up, try, up = ~isempty(gcp('nocreate')); catch, up = false; end, end
[cacheX, cacheD, cacheG] = deal([]);
held = zeros(1, 0);
sqp = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', ...
    'MaxFunctionEvaluations', polishEvals, 'MaxIterations', 500, 'ConstraintTolerance', 1e-6, ...
    'FiniteDifferenceStepSize', 1e-5, 'StepTolerance', 1e-9, 'UseParallel', up);
report = struct('metric', {}, 'value', {}, 'error', {}, 'target', {}, 'type', {}, 'tol', {}, 'held', {});
history = struct('metrics', {}, 'x', {});
for k = 1:numel(stages)
    spread = 0.3 - 0.15 * (k > 1);
    best = struct('f', inf, 'x', x);
    if max(constraints(x)) <= 1e-4
        best.f = objective(x);
    end
    e0 = inf; if isfinite(best.f), e0 = stageError(cached(best.x), stages(k)); end
    % 16 Oct 2026: a subspace SQP first - only the variables this metric
    % physically depends on (stage.vars: the tie rod for bump steer and
    % Ackermann, the ball joints for KPI / scrub / caster / trail, the
    % mounts for anti) move, the rest stay where the earlier stages put
    % them. Cheap, deterministic, and it is where the swarms kept failing
    % (a 7 deg bump steer the full-space search could not pull back).
    sub = getfield_or(stages(k), 'vars', []);
    if ~isempty(sub) && ~(isfinite(best.f) && e0 <= stages(k).tol / 100)
        sub = sub(sub >= 1 & sub <= numel(x));
        maskS = true(1, numel(x)); maskS(sub) = false;
        [xs0, lbs, ubs, expandS] = reduceFixed(x, lb, ub, maskS);
        if ~isempty(xs0)
            for jitter = [0 0.05 0.15]
                xj = min(max(xs0 + jitter * (rand(size(xs0)) - 0.5) .* (ubs - lbs), lbs), ubs);
                if ~isfinite(objective(expandS(xj))) && jitter == 0, continue, end
                [xs, fs] = fmincon(@(v) objective(expandS(v)), xj, [], [], [], [], lbs, ubs, @(v) constraints(expandS(v)), sqp);
                xs = expandS(xs);
                if max(constraints(xs)) <= 1e-4 && fs < best.f, best = struct('f', fs, 'x', xs); end
                if isfinite(best.f) && stageError(cached(best.x), stages(k)) <= stages(k).tol, break, end
            end
        end
    end
    for swarm = 1:maxSwarms + 1
        if isfinite(best.f) && stageError(cached(best.x), stages(k)) <= stages(k).tol / 100, break, end
        wide = spread * (1 + (swarm > 3));
        if swarm > maxSwarms
            % 14 Oct 2026: one extra restart over the WHOLE box when the six
            % local swarms made no progress - a stage whose variables an
            % earlier stage parked on a constraint boundary needs the jump;
            % 16 Oct: also when the target is still missed by 10 tolerances
            eNow = inf; if isfinite(best.f), eNow = stageError(cached(best.x), stages(k)); end
            if ~(isfinite(best.f) && eNow < e0 - 1e-12) || eNow > 10 * stages(k).tol, wide = 1.0; else, break, end
        end
        init = [x; min(max(x + (rand(nStarts - 1, numel(x)) - 0.5) .* (ub - lb) * wide, lb), ub)];
        pso = optimoptions('particleswarm', 'SwarmSize', max(swarmSize, nStarts), 'MaxIterations', swarmIters, ...
            'InitialSwarmMatrix', init, 'Display', 'off', 'UseParallel', up);
        starts = particleswarm(@penalised, numel(x), lb, ub, pso);
        if swarm == 1, starts = [x; starts]; end
        for x0 = starts.'
            if ~isfinite(objective(x0.')), continue, end
            [xs, fs] = fmincon(@objective, x0.', [], [], [], [], lb, ub, @constraints, sqp);
            if max(constraints(xs)) <= 1e-4 && fs < best.f
                best = struct('f', fs, 'x', xs);
            end
        end
    end
    x = best.x;
    d = cached(x);
    report(k) = struct('metric', stages(k).metric, 'value', d.(stages(k).metric), 'error', stageError(d, stages(k)), ...
        'target', stages(k).target, 'type', stages(k).type, 'tol', stages(k).tol, 'held', 0);
    held(k) = report(k).error + stages(k).tol;
    report(k).held = held(k);                                % the level every later stage (and the polish) keeps this one within
    history(k) = struct('metrics', d, 'x', x);
    msg = sprintf('%-8s stage %2d  %-14s %9.4f   error %.4f', label, k, stages(k).metric, report(k).value, report(k).error);
    fprintf('%s\n', msg); progress(k, msg);
end
d = cached(x);
for k = 1:numel(stages)
    report(k).value = d.(stages(k).metric);
    report(k).error = stageError(d, stages(k));
end

    function f = objective(x)
        m = cached(x);
        e = arrayfun(@(s) stageError(m, s) / s.tol, stages(k:end));
        f = e(1)^2 + 1e-4 * sum(e(2:end).^2);
    end

    function f = penalised(x)
        f = objective(x) + 1e4 * sum(max(constraints(x), 0).^2);
        if ~isfinite(f), f = 1e12; end
    end

    function [cc, ceq] = constraints(x)
        [m, g] = cached(x);
        e = arrayfun(@(s) stageError(m, s), stages(1:k-1));
        cc = [g; e(:) - held(1:k-1).'];
        cc(~isfinite(cc)) = 1e3;
        ceq = [];
    end

    function [d, g] = cached(x)
        if ~isequal(x, cacheX)
            [cacheD, cacheG] = evaluate(x);
            cacheX = x;
        end
        d = cacheD;
        g = cacheG;
    end
end
