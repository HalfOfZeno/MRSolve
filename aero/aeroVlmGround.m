function R = aeroVlmGround(xs, zs, span, ns, opts)
%AEROVLMGROUND Vortex-lattice lifting surface over a ground plane (method of images), for the undertray / floor.
% (21 Nov 2026, body / cooling / undertray study.) Classical horseshoe-vortex VLM (Katz & Plotkin, "Low-Speed
% Aerodynamics", 2nd ed., ch. 12): bound vortex on the panel quarter-chord, control point on the three-quarter chord,
% trailing legs parallel to the free stream, flow tangency at the control points; the ground z = 0 is a symmetry plane,
% enforced with a mirror-image lattice of opposite circulation (Katz, "Race Car Aerodynamics", ch. 4 / 5).
%
%   R = aeroVlmGround(xs, zs, span)            camber line (xs, zs) in m, one chordwise row of stations, rectangular
%   R = aeroVlmGround(xs, zs, span, ns, opts)  planform of full span `span` m; ns spanwise panels (cosine), default 16
%   opts.ground  true (default) | false (free air, for the tests)
%   opts.Lfar    trailing-leg length, m (default 200)
% Inviscid and thin: no thickness, no separation, no boundary layer. The suite uses it ONLY for the spanwise and
% chordwise SHAPE of the floor load (edge leakage), not for its level - see aeroFloor.
% OUTPUT R: ClA (lift area, + = away from the ground: a floor gives a negative value), xcp (m), Gamma (nx x ns, per
% unit free-stream speed), strip (1 x ns sectional lift-area per unit span), ys (strip centres), chord (nx x 1
% chordwise lift-area per unit chord at the panel x, summed over the span), xq (panel quarter-chord x).
if nargin < 4 || isempty(ns), ns = 16; end
if nargin < 5, opts = struct(); end
gnd = getfield_or(opts, 'ground', true); Lfar = getfield_or(opts, 'Lfar', 200);
xs = xs(:); zs = zs(:); nx = numel(xs) - 1;
eta = 0.5 * (1 - cos(linspace(0, pi, ns + 1))); ys = -span / 2 + span * eta(:);
dx = diff(xs); dz = diff(zs);
xq = xs(1:end-1) + 0.25 * dx; zq = zs(1:end-1) + 0.25 * dz; xp = xs(1:end-1) + 0.75 * dx; zp = zs(1:end-1) + 0.75 * dz;
tl = hypot(dx, dz); nrm = [-dz ./ tl, zeros(nx, 1), dx ./ tl];                      % panel normals (x, y, z)
[J, I] = meshgrid(1:ns, 1:nx);                                                     % panel (i chordwise, j spanwise)
I = I(:); J = J(:); N = nx * ns;
A = [xq(I), ys(J), zq(I)]; B = [xq(I), ys(J + 1), zq(I)];
P = [xp(I), 0.5 * (ys(J) + ys(J + 1)), zp(I)]; Nn = nrm(I, :);
M = hsInfluence(P, A, B, Nn, Lfar);
if gnd
    Ai = A; Ai(:, 3) = -Ai(:, 3); Bi = B; Bi(:, 3) = -Bi(:, 3);
    M = M - hsInfluence(P, Ai, Bi, Nn, Lfar);
end
rhs = -Nn(:, 1);                                                                   % unit free stream along +x
G = M \ rhs;
dy = ys(J + 1) - ys(J);
F = 2 * G .* dy;                                                                   % lift area of each panel (Kutta-Joukowski)
R = struct();
R.ClA = sum(F); R.xcp = sum(F .* xq(I)) / R.ClA;
R.Gamma = reshape(G, nx, ns);
Fm = reshape(F, nx, ns); R.strip = sum(Fm, 1) ./ diff(ys(:))'; R.ys = 0.5 * (ys(1:end-1) + ys(2:end))';
R.chord = sum(Fm, 2) ./ dx; R.xq = xq;
end

function M = hsInfluence(P, A, B, Nn, Lfar)
% normal velocity at P (N x 3) induced by unit horseshoe vortices A->B with legs to +x infinity (memory-light: by rows)
N = size(P, 1); K = size(A, 1); M = zeros(N, K);
Ainf = A; Ainf(:, 1) = Ainf(:, 1) + Lfar; Binf = B; Binf(:, 1) = Binf(:, 1) + Lfar;
blk = 256;
for r0 = 1:blk:N
    r = r0:min(r0 + blk - 1, N);
    V = seg(P(r, :), Ainf, A) + seg(P(r, :), A, B) + seg(P(r, :), B, Binf);
    M(r, :) = V(:, :, 1) .* Nn(r, 1) + V(:, :, 2) .* Nn(r, 2) + V(:, :, 3) .* Nn(r, 3);
end
end

function V = seg(P, A, B)
% Biot-Savart velocity of unit straight segments A->B at points P: returns n x k x 3
n = size(P, 1); k = size(A, 1);
r1x = P(:, 1) - A(:, 1)'; r1y = P(:, 2) - A(:, 2)'; r1z = P(:, 3) - A(:, 3)';
r2x = P(:, 1) - B(:, 1)'; r2y = P(:, 2) - B(:, 2)'; r2z = P(:, 3) - B(:, 3)';
cx = r1y .* r2z - r1z .* r2y; cy = r1z .* r2x - r1x .* r2z; cz = r1x .* r2y - r1y .* r2x;
c2 = cx.^2 + cy.^2 + cz.^2;
n1 = sqrt(r1x.^2 + r1y.^2 + r1z.^2); n2 = sqrt(r2x.^2 + r2y.^2 + r2z.^2);
r0x = (B(:, 1) - A(:, 1))'; r0y = (B(:, 2) - A(:, 2))'; r0z = (B(:, 3) - A(:, 3))';
kk = ((r0x .* r1x + r0y .* r1y + r0z .* r1z) ./ n1 - (r0x .* r2x + r0y .* r2y + r0z .* r2z) ./ n2) ./ (4 * pi * c2);
kk(c2 < 1e-12) = 0;
V = zeros(n, k, 3); V(:, :, 1) = cx .* kk; V(:, :, 2) = cy .* kk; V(:, :, 3) = cz .* kk;
end
