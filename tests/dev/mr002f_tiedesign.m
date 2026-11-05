function [c, d, g, x] = mr002f_tiedesign(c1, rp, ackMin, lb, ub, maxEval)
%MR002F_TIEDESIGN (5 Nov 2026, designer-led MR002F front) With the wishbones frozen, place the tie rod (outer + rack
% end, x = [TRO TRI]) for the least bump steer subject to Ackermann >= ackMin and every evaluateCornerR hard constraint
% (inner-tyre clearance at lock with rp.rearLegBend, hairpin outer lock, rim, ...). Zero bump steer needs the tie rod on
% the front-view instant-centre line and of the right length (Milliken ch. 17; Smith, Tune to Win ch. 3); Ackermann is
% the plan-view steering-arm angle - the two are nearly independent, which is why this small problem is enough.
if nargin < 6, maxEval = 1200; end
x0 = [c1.tie.outer c1.tie.inner]; x0 = min(max(x0, lb), ub);
o = optimoptions('fmincon', 'Display', 'off', 'MaxFunctionEvaluations', maxEval, 'Algorithm', 'sqp');
x = fmincon(@(x) obj(x, c1, rp), x0, [], [], [], [], lb, ub, @(x) nlc(x, c1, rp, ackMin), o);
c = setTie(c1, x); [d, g] = evaluateCornerR(c, rp);
end

function c = setTie(c, x)
c.tie.outer = x(1:3); c.tie.inner = x(4:6);
end

function f = obj(x, c1, rp)
d = evaluateCornerR(setTie(c1, x), rp); f = abs(d.bumpSteer); if ~isfinite(f), f = 1e3; end
end

function [cc, ce] = nlc(x, c1, rp, ackMin)
[d, g] = evaluateCornerR(setTie(c1, x), rp); g(~isfinite(g)) = 1e3;
a = d.ackermann; if ~isfinite(a), a = -1e3; end
cc = [g; (ackMin - a) / 10]; ce = [];
end
