function [c, gmax, info] = feasSeed(c, rp, axle, stage, maxEvals)
%FEASSEED A feasible start for a ranked corner solve (17 Nov 2026, MR003 F03A / R03A; shadow runs/_dev/hosts).
% Minimises the worst constraint row (epigraph: min t s.t. g(x) <= t, SQP) over the corner (stage 'corner') or the
% actuation ('actuation') variables inside their boxes. It only finds a START: the run then does the full ranked solve
% (every stage, nStarts swarms, polish) from it; F02B / F02C showed that lexOptimize keeps an infeasible seed when its
% swarms find nothing feasible, so the seed must already sit in the feasible set or next to it.
if nargin < 5, maxEvals = 20000; end
if strcmp(stage, 'corner'), [x, lb, ub, unpack] = rankedCornerVariables(c, rp); ev = @(v) gC(unpack(v(:).'));
else, [x, lb, ub, unpack] = rankedActuationVariables(c, rp); ev = @(v) gA(unpack(v(:).')); end
x = min(max(x(:), lb(:)), ub(:)); g0 = ev(x); t0 = max(g0);
opt = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', maxEvals, 'MaxIterations', 2000, ...
    'ConstraintTolerance', 1e-7, 'FiniteDifferenceStepSize', 1e-5);
z0 = [x; t0]; lbz = [lb(:); -1e3]; ubz = [ub(:); 1e4];
[z, ~, ef] = fmincon(@(z) z(end), z0, [], [], [], [], lbz, ubz, @(z) deal(ev(z(1:end-1)) - z(end), []), opt);
xb = z(1:end-1); gb = ev(xb);
if max(gb) > t0, xb = x; gb = g0; end
c = unpack(xb(:).'); gmax = max(gb); info = struct('g0max', t0, 'exitflag', ef, 'rowsViolated', find(gb > 1e-6)');
    function g = gC(cc), [~, g] = evaluateCornerR(cc, rp); g = g(:); g(~isfinite(g)) = 1e3; end
    function g = gA(cc), [~, g] = evaluateActuationR(cc, rp); g = g(:); g(~isfinite(g)) = 1e3; end
end
