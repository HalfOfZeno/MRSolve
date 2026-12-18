function s = msRow(name, r, r0)
%MSROW One result line of the mass study (r from msEval; r0 the reference for the deltas).
if nargin < 3 || isempty(r0), r0 = r; end
if ~isempty(r.err), s = sprintf('%-34s ERROR %s', name, r.err); fprintf('%s\n', s); return, end
s = sprintf('%-34s ok %d fail %2d K %7.1f tube %7.3f gus %5.2f (%2d m, %2d ends) mass %7.3f pts %8.3f | d kg %+6.3f dK %+7.1f dpts %+6.3f | views %d%d%d zm %d pk %d worst %.3f pass %d', ...
    name, r.ok, r.fail, r.K, r.tube_kg, r.gusset_kg, r.nG, r.hot, r.mass, r.pts, r.mass - r0.mass, r.K - r0.K, r.pts - r0.pts, r.views(1), r.views(2), r.views(3), r.zeroModes, r.pickFail, r.worst, r.passes);
fprintf('%s\n', s);
end
