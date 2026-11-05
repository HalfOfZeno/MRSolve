function [c, d, g, x] = mr002f_ackprobe2(c1, rp, ackMin, maxEval)
%MR002F_ACKPROBE2 (5 Nov 2026) Is the Ackermann band reachable with the arms free? From corner c1, minimise roll
% camber subject to Ackermann >= ackMin and evaluateCornerR's hard constraints, over the ball joints, the front-leg
% pickups (rp.cornerBox) and the tie-rod points; the rear-leg pickups stay on the Front Hoop (fixed).
% x = [UBJ LBJ UMF LMF TRO TRI] (18).
if nargin < 4, maxEval = 1500; end
cb = rp.cornerBox;
x0 = [c1.upper.bj c1.lower.bj c1.upper.mf c1.lower.mf c1.tie.outer c1.tie.inner];
lb = [c1.upper.bj - 40, c1.lower.bj - 40, cb.upper_mf(1, :), cb.lower_mf(1, :), [-110 465 150], cb.tie_inner(1, :)];
ub = [c1.upper.bj + 40, c1.lower.bj + 40, cb.upper_mf(2, :), cb.lower_mf(2, :), [150 560 420], cb.tie_inner(2, :)];
x0 = min(max(x0, lb), ub);
o = optimoptions('fmincon', 'Display', 'off', 'MaxFunctionEvaluations', maxEval, 'Algorithm', 'sqp');
x = fmincon(@(x) obj(x, c1, rp), x0, [], [], [], [], lb, ub, @(x) nlc(x, c1, rp, ackMin), o);
c = setX(c1, x); [d, g] = evaluateCornerR(c, rp);
end

function c = setX(c, x)
c.upper.bj = x(1:3); c.lower.bj = x(4:6); c.upper.mf = x(7:9); c.lower.mf = x(10:12);
c.tie.outer = x(13:15); c.tie.inner = x(16:18);
end

function f = obj(x, c1, rp)
d = evaluateCornerR(setX(c1, x), rp); f = d.rollCamber;
if ~isfinite(f), f = 1e3; end
end

function [cc, ce] = nlc(x, c1, rp, ackMin)
[d, g] = evaluateCornerR(setX(c1, x), rp); g(~isfinite(g)) = 1e3;
a = d.ackermann; if ~isfinite(a), a = -1e3; end
cc = [g; (ackMin - a) / 10]; ce = [];
end
