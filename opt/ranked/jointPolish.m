function [x, report, info] = jointPolish(x, lb, ub, evaluate, stages, opts)
%JOINTPOLISH The step after the lexicographic stages (16 Oct 2026): from the
% ranked design, minimise the SUM of every stage's squared error (each
% scaled by its tolerance) subject to the hard constraints and to the
% stages that have a price in event points (stage.hold = true: the roll
% camber coefficient, the roll-centre height) staying within their
% achieved error + tolerance. Why: a lexicographic stage holds whatever it
% achieved, so a stage that lands far from its target (bump steer 0.5 deg
% rms on a 0.02 tolerance) freezes the geometry for every later stage even
% though it is already poor - the first full ranked runs ended with 59 mm of
% scrub and -5 deg of caster behind a 0.5 deg bump-steer hold. The polish
% lets the kinematic targets that have no price in points trade against
% each other at their tolerances' exchange rate, while the point-valued
% ones keep what the ranking says they are worth.
%
%   [x, report, info] = jointPolish(x, lb, ub, evaluate, stages, opts)
%     evaluate(x) -> [d, g] as lexOptimize; stages as lexOptimize's with an
%     optional .hold (logical) per stage; opts.held (lexOptimize's
%     [report.held]: the levels the point-valued stages are kept within),
%     opts.polishEvals (default 4000), opts.swarm (default true: one
%     particle swarm around x before the SQP)
%   report: per-stage value / error before and after; info.improved, .J0, .J,
%   .skipped (nothing unmet to trade), .traded / .kept (metric names)
if nargin < 6 || isempty(opts), opts = struct(); end
polishEvals = getfield_or(opts, 'polishEvals', 4000);
useSwarm = getfield_or(opts, 'swarm', true);
[cacheX, cacheD, cacheG] = deal([]);
stages = reshape(stages, 1, []);
d0 = cached(x);
e0 = arrayfun(@(s) stageError(d0, s), stages);                    % 1 x nS
tolv = [stages.tol];
hold = logical(arrayfun(@(s) getfield_or(s, 'hold', false), stages));
% what the polish must not break: the point-valued stages at the level the
% lexicographic pass held them (opts.held from lexOptimize's report, else
% their current error + tol), and every target that is already met at its
% tolerance; it minimises only what is still unmet
heldAt = e0 + tolv;
hl = getfield_or(opts, 'held', []); if numel(hl) == numel(stages), heldAt(hold) = hl(hold); end
met = ~hold & e0 <= tolv;
keep = hold | met; heldAt(met) = tolv(met);
free = ~keep;
report = []; info = struct('J0', 0, 'J', 0, 'improved', false, 'skipped', true);
if ~any(free), return, end
J0 = objective(x);
best = struct('f', J0, 'x', x);
sqp = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', polishEvals, ...
    'MaxIterations', 400, 'ConstraintTolerance', 1e-6, 'FiniteDifferenceStepSize', 1e-5, 'StepTolerance', 1e-9);
starts = x;
if useSwarm && numel(x) > 0
    n = max(20, 2 * numel(x));
    init = [x; min(max(x + (rand(n - 1, numel(x)) - 0.5) .* (ub - lb) * 0.15, lb), ub)];
    pso = optimoptions('particleswarm', 'SwarmSize', n, 'MaxIterations', 40, 'InitialSwarmMatrix', init, 'Display', 'off');
    xs = particleswarm(@penalised, numel(x), lb, ub, pso);
    starts = [x; xs];
end
for x0 = starts.'
    if ~isfinite(objective(x0.')), continue, end
    [xs, fs] = fmincon(@objective, x0.', [], [], [], [], lb, ub, @constraints, sqp);
    if max(constraints(xs)) <= 1e-4 && fs < best.f - 1e-12, best = struct('f', fs, 'x', xs); end
end
x = best.x;
d = cached(x);
report = struct('metric', {stages.metric}, 'before', num2cell(arrayfun(@(s) d0.(s.metric), stages)), 'after', num2cell(arrayfun(@(s) d.(s.metric), stages)), ...
    'errorBefore', num2cell(e0), 'errorAfter', num2cell(arrayfun(@(s) stageError(d, s), stages)), 'tol', num2cell(tolv), 'held', num2cell(keep));
info = struct('J0', J0, 'J', best.f, 'improved', best.f < J0 - 1e-12, 'skipped', false, 'traded', {{stages(free).metric}}, 'kept', {{stages(keep).metric}});

    function f = objective(x)
        m = cached(x);
        e = arrayfun(@(s) stageError(m, s), stages) ./ tolv;
        f = sum(e(free).^2);
    end

    function f = penalised(x)
        f = objective(x) + 1e4 * sum(max(constraints(x), 0).^2);
        if ~isfinite(f), f = 1e12; end
    end

    function [cc, ceq] = constraints(x)
        [m, g] = cached(x);
        e = arrayfun(@(s) stageError(m, s), stages);
        cc = [g(:); (e(keep) - heldAt(keep))'];
        cc(~isfinite(cc)) = 1e3;
        ceq = [];
    end

    function [d, g] = cached(x)
        if ~isequal(x, cacheX)
            [cacheD, cacheG] = evaluate(x);
            cacheX = x;
        end
        d = cacheD; g = cacheG;
    end
end
