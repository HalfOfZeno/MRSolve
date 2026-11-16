function SE = surfaceEnvelope(S, opts)
%SURFACEENVELOPE The FS 2027 T 1.1.18 surface envelope as a convex hull (16 Nov 2026), for CV 1.3.1 (every intake part
% inside it) and CV 2.2.2 (fuel system).
% T 1.1.18: the surface of the union of the rollover protection envelope (T 1.1.16: the primary structure, the plane from
% the main-hoop top to the front-hoop top and the plane from the main-hoop top to the rearmost T 3.2 structure) and the
% volume defined by the main-hoop top and the outside edges of the four tyres, a plane from the main-hoop top to the top
% of the front bulkhead, a plane from the main-hoop top to the rearmost T 3.2 structure, and the side-view projection of
% the lower boundaries of the rollover protection envelope.
% MODEL: the CONVEX HULL of the main-hoop top, the front-hoop top, the front-bulkhead top corners, the rear-post top
% corners (the rearmost T 3.2 structure: the post is main-hoop bracing support, T 1.1.15 / T 3.11.5) and the outside edge
% (outer sidewall circle) of each tyre at static ride height. For the intake behind the main hoop the governing faces -
% main-hoop top -> rear-post top, main-hoop top -> rear-tyre outer edges - are planes of the rule itself; where the union
% is concave the hull over-states the envelope, so concave corners need the CAD check. The MR002F plan read the rearmost
% structure as the main-hoop brace node (Z ~605): opts.rearTopZ reproduces that stricter reading.
%   SE = surfaceEnvelope(S)          SE = surfaceEnvelope(S, opts)
%   opts.tyreR   tyre outer radius (default 261.5: 523 mm, MR002F plan, Hoosier 20.0 x 7.5-13)
%   opts.tyreW   tyre width (default 190.5)
%   opts.wheelZ  wheel-centre height at static ride height (default 255)
%   opts.frontWheelY / rearWheelY  wheel-centre |Y| (default 625 / S.rearWheelY, 605: tracks 1250 / 1210)
%   opts.rearTopZ  height of the rearmost structure's top (default S.post.zTop)
%   SE.points (n x 3), SE.A / SE.b (facets, A * p' <= b inside), SE.dist(P): signed distance to the boundary, mm
%   (+ inside; for a point inside a convex hull this IS the distance to the surface)
if nargin < 2 || isempty(opts), opts = struct(); end
R = getfield_or(opts, 'tyreR', 261.5); W = getfield_or(opts, 'tyreW', 190.5); zc = getfield_or(opts, 'wheelZ', 255);
yF = getfield_or(opts, 'frontWheelY', 625); yR = getfield_or(opts, 'rearWheelY', getfield_or(S, 'rearWheelY', 605));
r = S.tubeR;
mhW = max(getfield_or(S.mh, 'yBend', 0) - getfield_or(S.mh, 'r', 0), 0);
fhW = max(getfield_or(S.fh, 'y', 0) - getfield_or(S.fh, 'r', 0), 0);
fhTop = S.fh.topSurf;
zPost = getfield_or(opts, 'rearTopZ', getfield_or(S.post, 'zTop', 722.9));
Pt = [S.mh.topSurf(1), -mhW, S.mh.topSurf(2); S.mh.topSurf(1), mhW, S.mh.topSurf(2)
      fhTop(1), -fhW, fhTop(2); fhTop(1), fhW, fhTop(2)
      S.bh.x, -S.bh.y, S.bh.z1 + r; S.bh.x, S.bh.y, S.bh.z1 + r
      S.post.x, -S.post.y, zPost; S.post.x, S.post.y, zPost];
a = linspace(0, 2 * pi, 37)'; a(end) = [];
for w = [0, yF + W / 2; S.L, yR + W / 2]'
    for sd = [-1 1]
        Pt = [Pt; w(1) + R * cos(a), sd * w(2) + 0 * a, zc + R * sin(a)]; %#ok<AGROW>
    end
end
K = convhulln(Pt);
c0 = mean(Pt, 1);
nF = size(K, 1); A = zeros(nF, 3); b = zeros(nF, 1);
for k = 1:nF
    p1 = Pt(K(k, 1), :); n = cross(Pt(K(k, 2), :) - p1, Pt(K(k, 3), :) - p1); n = n / norm(n);
    if n * (c0 - p1)' > 0, n = -n; end            % outward
    A(k, :) = n; b(k) = n * p1';
end
SE = struct('points', Pt, 'A', A, 'b', b, 'dist', @(P) min(b' - P * A', [], 2), ...
    'note', 'T 1.1.18 convex hull: MH top, FH top, bulkhead top, rear-post top, tyre outer edges');
end
