function [xr, lbr, ubr, expand] = reduceFixed(x, lb, ub, mask)
%REDUCEFIXED Drop the held entries of a design vector before an optimizer
% sees it, and return expand(v) that puts them back at their held values
% (16 Oct 2026). Works for every solver (no reliance on lb == ub handling).
%   [xr, lbr, ubr, expand] = reduceFixed(x, lb, ub, mask)
mask = logical(mask(:)');
xr = x(~mask); lbr = lb(~mask); ubr = ub(~mask);
held = x;
expand = @(v) put(held, mask, v);
end

function x = put(held, mask, v)
x = held; x(~mask) = v;
end
