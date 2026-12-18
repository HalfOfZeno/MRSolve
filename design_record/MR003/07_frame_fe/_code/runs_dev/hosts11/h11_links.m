function L = h11_links(c, rp)
%H11_LINKS Information only (no solver row exists for these, 19 Nov 2026): smallest CENTRE-LINE distance over the wheel
% travel (every 1 mm of rp.travelDesign) between the actuation parts and the suspension links of the same corner:
% wishbone legs (pickup -> ball joint), tie rod / toe link. The pushrod is not compared with the legs of the arm it stands
% on. Also the distance from every inboard pickup bolt centre to the rocker axle segment [p1, p2] and to the damper eye.
z = (rp.travelDesign(1):1:rp.travelDesign(2)).'; pose = solveTravelR(c, z, 0); ok = find(pose.valid(:)).'; s = linspace(0, 1, 41).';
u = (c.rocker.p2 - c.rocker.p1) / norm(c.rocker.p2 - c.rocker.p1); eye = c.damper.chassis;
nm = {'upper front leg', 'upper rear leg', 'lower front leg', 'lower rear leg', 'tie rod / toe link'};
isPull = strcmpi(getfield_or(c.pushrod, 'arm', 'lower'), 'upper'); own = [3 4]; if isPull, own = [1 2]; end
m = inf(3, 5);
for kk = ok
    seg = {c.upper.mf, pose.UBJ(kk, :); c.upper.mr, pose.UBJ(kk, :); c.lower.mf, pose.LBJ(kk, :); c.lower.mr, pose.LBJ(kk, :); pose.TRI(kk, :), pose.TRO(kk, :)};
    RP = pose.RP(kk, :); RD = pose.RD(kk, :); PO = pose.PO(kk, :);
    fP = c.rocker.p1 + ((RP - c.rocker.p1) * u.') * u; fD = c.rocker.p1 + ((RD - c.rocker.p1) * u.') * u;
    Q = {[fP + s .* (RP - fP); fD + s .* (RD - fD); c.rocker.p1 + s .* (c.rocker.p2 - c.rocker.p1)], RD + s .* (eye - RD), PO + s .* (RP - PO)};
    for j = 1:5
        A = seg{j, 1}; B = seg{j, 2};
        for q = 1:3
            if q == 3 && any(own == j), continue, end
            t = min(max(((Q{q} - A) * (B - A).') / ((B - A) * (B - A).'), 0), 1); m(q, j) = min(m(q, j), min(vecnorm(Q{q} - (A + t .* (B - A)), 2, 2)));
        end
    end
end
part = {'rocker', 'damper', 'pushrod'};
for q = 1:3, [v, j] = min(m(q, :)); L.(part{q}) = v; L.([part{q} 'Link']) = nm{j}; end
pk = {'upper.mf', 'upper.mr', 'lower.mf', 'lower.mr', 'tie.inner'}; ax = c.rocker.p2 - c.rocker.p1; da = inf; de = inf;
for j = 1:5
    f = strsplit(pk{j}, '.'); R = c.(f{1}).(f{2}); t = min(max(((R - c.rocker.p1) * ax.') / (ax * ax.'), 0), 1); v = norm(R - (c.rocker.p1 + t * ax));
    if v < da, da = v; L.axlePickup = pk{j}; end
    v = norm(R - eye); if v < de, de = v; L.eyePickup = pk{j}; end
end
L.axleToPickup = da; L.eyeToPickup = de;
end
