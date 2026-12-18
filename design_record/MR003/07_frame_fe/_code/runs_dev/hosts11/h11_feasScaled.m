function [c, gmax, info] = h11_feasScaled(c, rp, maxEvals)
%H11_FEASSCALED feasSeed (runs/_dev/hosts/feasSeed.m: min of the worst actuation row, epigraph SQP, same options) with the
% dimensionless rows scaled (19 Nov 2026, hosts11). The rows of evaluateActuationR mix millimetres with ratios: at the
% rear feasSeed stopped where 0.17 mm of tube clearance balanced a motion ratio 0.17 below its 0.9 floor. Here the
% motion-ratio, progression and transmission-angle (sine) rows count x 100, so 0.01 of ratio weighs like 1 mm. The
% feasible set is the same (g <= 0); only the path to it changes. gmax is returned UNSCALED.
if nargin < 3, maxEvals = 30000; end
[x, lb, ub, unpack] = rankedActuationVariables(c, rp); x = min(max(x(:), lb(:)), ub(:));
[~, g0, names] = evaluateActuationR(unpack(x.'), rp); w = ones(numel(g0), 1);
w(ismember(names, {'motion ratio >= lo', 'motion ratio <= hi', 'progression >= 1', 'progression <= 1.15', 'transmission angle'})) = 100;
g0 = g0(:); g0(~isfinite(g0)) = 1e3; t0 = max(w .* g0);
opt = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', 'MaxFunctionEvaluations', maxEvals, 'MaxIterations', 2000, ...
    'ConstraintTolerance', 1e-7, 'FiniteDifferenceStepSize', 1e-5);
[zb, ~, ef] = fmincon(@(z) z(end), [x; t0], [], [], [], [], [lb(:); -1e3], [ub(:); 1e5], @(z) deal(gw(z(1:end - 1)) - z(end), []), opt);
xb = zb(1:end - 1); gb = gw(xb);
if max(gb) > t0, xb = x; end
c = unpack(xb(:).'); [~, gu] = evaluateActuationR(c, rp); gu = gu(:); gu(~isfinite(gu)) = 1e3; gmax = max(gu);
info = struct('g0max', max(g0), 'exitflag', ef, 'rowsViolated', find(gu > 1e-6).');
    function g = gw(v), [~, g] = evaluateActuationR(unpack(v(:).'), rp); g = g(:); g(~isfinite(g)) = 1e3; g = w .* g; end
end
