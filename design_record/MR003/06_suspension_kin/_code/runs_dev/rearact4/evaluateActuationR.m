function [d, g, rowNames] = evaluateActuationR(c, rp)
%EVALUATEACTUATIONR (SHADOW runs/_dev/rearact4, 21 Nov 2026) = runs/_dev/rearact/evaluateActuationR (copied as evaluateActuationR_eh, unchanged)
% + the PARALLEL-TO-HOST-TUBE rocker concept rows (rp.earHost.axisTube = {'CU', 'PM'}):
%   (1) rocker axis within earHost.axisTol deg of the host tube axis (CU-PM: (0.995, 0, 0.102))
%   (2) both ear centres within earHost.Lmax of that tube's surface (perpendicular to the tube), so both ear plates weld to that one tube
%   (3) both ear planes cross the tube at least 15 mm from either end node (clear of the node welds and gussets)
if nargout > 2, [d, g, rowNames] = evaluateActuationR_eh(c, rp); else, [d, g] = evaluateActuationR_eh(c, rp); end
eh = getfield_or(rp, 'earHost', []); RF = getfield_or(rp, 'realFrame', []);
if ~isstruct(eh) || ~isfield(eh, 'axisTube') || ~isstruct(RF), return, end
nmT = RF.names(:); t = find(contains(nmT, eh.axisTube{1}) & contains(nmT, eh.axisTube{2}), 1);
if isempty(t), error('rearact4: host tube %s-%s not in the real frame', eh.axisTube{1}, eh.axisTube{2}); end
A = RF.T(t, 1:3); B = RF.T(t, 4:6); r = RF.T(t, 7); L = norm(B - A); w = (B - A) / L;
p1 = c.rocker.p1; p2 = c.rocker.p2; u = (p2 - p1) / norm(p2 - p1);
ang = acosd(min(1, abs(u * w'))); gA = ang - eh.axisTol;
E = [p1; p2]; gL = zeros(2, 1); gS = zeros(2, 1); lev = zeros(1, 2);
for k = 1:2
    v = E(k, :) - A; s = v * w'; lev(k) = norm(v - s * w) - r; gL(k) = lev(k) - eh.Lmax; gS(k) = max(15 - s, s - (L - 15));
end
g = [g(:); gA; gL; gS];
d.axisAngle = ang; d.axisTubeLever = lev; d.axisTube = RF.names{t};
if nargout > 2, rowNames = [rowNames(:); {'rocker axis parallel to the host tube'; 'ear p1 lever to the host tube <= Lmax'; 'ear p2 lever to the host tube <= Lmax'; ...
        'ear p1 inside the host tube span (15 mm from the nodes)'; 'ear p2 inside the host tube span (15 mm from the nodes)'}]; end
end
