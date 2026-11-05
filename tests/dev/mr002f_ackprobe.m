function [x, d, g, info] = mr002f_ackprobe(c1, rp, lb, ub, x0, dropRows, maxEval)
%MR002F_ACKPROBE (5 Nov 2026) Ackermann ceiling of a front corner with its arms frozen: maximise the Ackermann
% metric over the tie-rod outer / inner points (x = [TRO TRI]) under evaluateCornerR's hard constraints, optionally
% with some constraint rows dropped, to find which constraint caps Ackermann.
if nargin < 6, dropRows = []; end
if nargin < 7, maxEval = 900; end
o = optimoptions('fmincon', 'Display', 'off', 'MaxFunctionEvaluations', maxEval, 'Algorithm', 'sqp');
x = fmincon(@(x) obj(x, c1, rp), x0, [], [], [], [], lb, ub, @(x) nlc(x, c1, rp, dropRows), o);
[d, g] = evaluateCornerR(setTie(c1, x), rp);
info.active = find(g > -1e-2)';
end

function c = setTie(c, x)
c.tie.outer = x(1:3); c.tie.inner = x(4:6);
end

function f = obj(x, c1, rp)
d = evaluateCornerR(setTie(c1, x), rp); f = -d.ackermann;
if ~isfinite(f), f = 1e3; end
end

function [cc, ce] = nlc(x, c1, rp, dropRows)
[~, g] = evaluateCornerR(setTie(c1, x), rp); g(~isfinite(g)) = 1e3; g(dropRows) = -1; cc = g; ce = [];
end
