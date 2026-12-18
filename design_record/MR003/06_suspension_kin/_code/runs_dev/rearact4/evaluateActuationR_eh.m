function [d, g, rowNames] = evaluateActuationR_eh(c, rp)
%EVALUATEACTUATIONR (SHADOW runs/_dev/rearact, 21 Nov 2026) = runs/_dev/hosts11/evaluateActuationR (copied as evaluateActuationR_h11, unchanged)
% + the lead's EAR-HOST rows for the rear actuation re-solve (rp.earHost, from cc.actuationExtra.rear.earHost):
%   (1) each ear plane (normal = rocker axis, through c.rocker.p1 / p2) must land on an existing frame tube (rp.realFrame.T = r6.3e):
%       a tube whose surface comes within earHost.saddle (8 mm) of the plane, at an in-plane lever (ear centre to tube surface) <= earHost.Lmax (35 mm);
%       row = (smallest such lever) - Lmax, or 50 + (smallest out-of-plane gap - saddle) when no tube qualifies
%   (2) load line centred between the bearings: |mean axial position of the two arm points - bearing mid-point| <= earHost.centre (3 mm)
%       (systems r1 item 7: raw s0 >= 2 on the HK1516 pair needs the arms between the bearings)
%   (3) the ears axially clear of both rocker forks: |s_ear - s_arm| >= fork half-width + 4 (pushrod 12.06, damper 13.0: rockers r1), so the ear
%       support never crosses the arm sweep
%   (4) usable damper travel >= earHost.travelMin (51.2 mm, the R05B value: no regression)
if nargout > 2, [d, g, rowNames] = evaluateActuationR_h11(c, rp); else, [d, g] = evaluateActuationR_h11(c, rp); end
eh = getfield_or(rp, 'earHost', []); RF = getfield_or(rp, 'realFrame', []);
if ~isstruct(eh) || ~isstruct(RF) || ~isfield(RF, 'T'), return, end
p1 = c.rocker.p1; p2 = c.rocker.p2; u = (p2 - p1) / norm(p2 - p1); pm = (p1 + p2) / 2; T = RF.T; s = linspace(0, 1, 61)';
gE = zeros(1, 2); lev = zeros(1, 2); tname = {'', ''};
for k = 1:2
    E = [p1; p2]; E = E(k, :); best = inf; bestOff = inf; bn = '';
    for t = 1:size(T, 1)
        A = T(t, 1:3); B = T(t, 4:6); r = T(t, 7); P = A + s .* (B - A); v = P - E; ax = v * u'; off = abs(ax) - r; q = vecnorm(v - ax .* u, 2, 2) - r;
        ok = off <= eh.saddle; bestOff = min(bestOff, min(off));
        if any(ok), [qm, ~] = min(q(ok)); if qm < best, best = qm; bn = RF.names{t}; end, end
    end
    if isfinite(best), gE(k) = best - eh.Lmax; lev(k) = best; else, gE(k) = 50 + bestOff - eh.saddle; lev(k) = NaN; end
    tname{k} = bn;
end
sA = [(c.rocker.pushrod - pm) * u', (c.rocker.damper - pm) * u']; sE = [(p1 - pm) * u', (p2 - pm) * u']; hw = [12.06 13.0];
gC = abs(mean(sA)) - eh.centre; gF = -inf; for a = 1:2, for e = 1:2, gF = max(gF, hw(a) + 4 - abs(sE(e) - sA(a))); end, end
if isfield(eh, 'forks') && ~eh.forks, gF = -1; end   % RR3: the fork row off (ear support vs arm sweep checked on the drawn tabs instead)
gT = eh.travelMin - d.usableTravel;
g = [g(:); gE(:); gC; gF; gT];
d.earLever = lev; d.earHostTube = tname; d.armAxial = sA; d.armCentreOffset = mean(sA);
if nargout > 2, rowNames = [rowNames(:); {'ear host (p1): lever to a tube within the saddle <= Lmax'; 'ear host (p2): lever to a tube within the saddle <= Lmax'; ...
        'arms centred between the bearings'; 'ears clear of the rocker forks'; 'usable travel >= 51.2'}]; end
end
