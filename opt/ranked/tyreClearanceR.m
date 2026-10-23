function cl = tyreClearanceR(c, pose, links)
%TYRECLEARANCER Smallest distance (mm) from any link to the tyre / rim
% annulus (|axial| <= width/2, rimRadius <= radial <= radius) over all
% poses; negative is penetration. links: n-by-2 cell of end points, each
% Nx3 (per pose) or 1x3 (fixed).
t = reshape(linspace(0, 1, 15), 1, 1, []);
w = c.wheel;
cl = inf;
for k = 1:size(links, 1)
    P = links{k,1} + (links{k,2} - links{k,1}) .* t;
    v = P - pose.WC;
    a = sum(v .* pose.spin, 2);
    r = vecnorm(v - a .* pose.spin, 2, 2);
    da = max(abs(a) - w.width/2, 0);
    dr = max(max(w.rimRadius - r, r - w.radius), 0);
    dist = hypot(da, dr);
    in = da == 0 & dr == 0;
    dist(in) = -min(min(w.width/2 - abs(a(in)), r(in) - w.rimRadius), w.radius - r(in));
    cl = min(cl, min(dist(:)));
end
end
