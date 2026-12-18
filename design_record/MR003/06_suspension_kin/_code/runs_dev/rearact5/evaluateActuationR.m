function [d, g, rowNames] = evaluateActuationR(c, rp)
%EVALUATEACTUATIONR (SHADOW runs/_dev/rearact5, 21 Nov 2026) - RR5: rear rocker ears, lead decision: ONE ear on a welded BRIDGE PLATE at node PM
% (bridging PB-PM / PM-DHa; pseudo-tubes rp.realFrame.T rows rp.realFrame.plateRows, names 'BRIDGE ...'), the OTHER ear on an existing real tube.
% = runs/_dev/rearact/evaluateActuationR (RR3 ear-host rows) with: (1) ear-host row split by host type - for each ear the smallest in-plane lever to
% (i) a bridge-plate pseudo-tube and (ii) a real tube (mirror images and plates excluded), within the saddle; the row pair is the better of the two
% assignments (ear 1 plate + ear 2 tube, or ear 1 tube + ear 2 plate); (2) the plate pseudo-tubes count as ROCKER HOST for the (c) body rows (host
% rule: arm points 5 + 8 mm clear; patched evaluateActuationR_h11 here: rp.realFrame.rockerHostExtra), because the rocker sits between its own ears.
% Rows (a) axle-to-tube and the clevis row stay on every tube including the plate (the bolt / nut clearance to the plate is real).
if nargout > 2, [d, g, rowNames] = evaluateActuationR_h11(c, rp); else, [d, g] = evaluateActuationR_h11(c, rp); end
eh = getfield_or(rp, 'earHost', []); RF = getfield_or(rp, 'realFrame', []);
if ~isstruct(eh) || ~isstruct(RF) || ~isfield(RF, 'T'), return, end
p1 = c.rocker.p1; p2 = c.rocker.p2; u = (p2 - p1) / norm(p2 - p1); pm = (p1 + p2) / 2; T = RF.T; s = linspace(0, 1, 61)';
isPl = false(size(T, 1), 1); if isfield(RF, 'plateRows'), isPl(RF.plateRows) = true; end
isMir = contains(RF.names(:), 'mirror'); okT = ~isPl & ~isMir; okP = isPl & ~isMir;
lev = nan(2, 2); off = inf(2, 2); nmH = cell(2, 2);   % (ear, 1 = plate / 2 = tube)
for k = 1:2
    E = [p1; p2]; E = E(k, :);
    for t = 1:size(T, 1)
        if ~(okT(t) || okP(t)), continue, end
        h = 1 + okT(t); A = T(t, 1:3); B = T(t, 4:6); r = T(t, 7); P = A + s .* (B - A); v = P - E; ax = v * u'; of = abs(ax) - r; q = vecnorm(v - ax .* u, 2, 2) - r;
        ok = of <= eh.saddle; off(k, h) = min(off(k, h), min(of));
        if any(ok), qm = min(q(ok)); if isnan(lev(k, h)) || qm < lev(k, h), lev(k, h) = qm; nmH{k, h} = RF.names{t}; end, end
    end
end
gH = lev - eh.Lmax; nl = isnan(lev); gH(nl) = 50 + off(nl) - eh.saddle;
A1 = [gH(1, 1) gH(2, 2)]; A2 = [gH(1, 2) gH(2, 1)];
if max(A1) <= max(A2), gE = A1; asg = 1; tname = {nmH{1, 1}, nmH{2, 2}}; levU = [lev(1, 1) lev(2, 2)]; else, gE = A2; asg = 2; tname = {nmH{1, 2}, nmH{2, 1}}; levU = [lev(1, 2) lev(2, 1)]; end
if isfield(eh, 'plateBoth') && eh.plateBoth, gE = [gH(1, 1) gH(2, 1)]; asg = 3; tname = {nmH{1, 1}, nmH{2, 1}}; levU = lev(:, 1)'; end
sA = [(c.rocker.pushrod - pm) * u', (c.rocker.damper - pm) * u']; sE = [(p1 - pm) * u', (p2 - pm) * u']; hw = [12.06 13.0];
gC = abs(mean(sA)) - eh.centre; gF = -inf; for a = 1:2, for e = 1:2, gF = max(gF, hw(a) + 4 - abs(sE(e) - sA(a))); end, end
if isfield(eh, 'forks') && ~eh.forks, gF = -1; end
gT = eh.travelMin - d.usableTravel;
g = [g(:); gE(:); gC; gF; gT];
d.earLever = levU; d.earHostTube = tname; d.earAssign = asg; d.earLeverAll = lev; d.armAxial = sA; d.armCentreOffset = mean(sA);
if nargout > 2, rowNames = [rowNames(:); {'ear host A: lever to its host (plate / tube) <= Lmax'; 'ear host B: lever to its host (tube / plate) <= Lmax'; ...
        'arms centred between the bearings'; 'ears clear of the rocker forks'; 'usable travel >= travelMin'}]; end
end
