function [d, g, txt] = h11_show(c, rp, label, nTop)
%H11_SHOW Worst rows of evaluateActuationR by name (hosts11, 19 Nov 2026).
if nargin < 4, nTop = 12; end
[d, g, names] = evaluateActuationR(c, rp); assert(numel(names) == numel(g), 'row names %d vs rows %d', numel(names), numel(g));
[gs, ix] = sort(g, 'descend'); nv = nnz(g > 1e-6);
txt = sprintf('%s: %d rows, %d violated, worst %.5f\n', label, numel(g), nv, gs(1));
for k = 1:min(max(nv, 3), nTop), txt = [txt sprintf('   %10.4f  %s\n', gs(k), names{ix(k)})]; end %#ok<AGROW>
end
