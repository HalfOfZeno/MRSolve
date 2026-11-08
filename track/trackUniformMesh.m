function U = trackUniformMesh(track, ds_target)
%TRACKUNIFORMMESH A course resampled to a uniform ~1 m mesh from its heading
% (8 Nov 2026), exactly as the track library's geom.nodes_from_heading:
% Theta(s) = integral of kappa (piecewise linear through the nodes of a
% build_track course), N = round(L / ds) nodes, kappa_i = (Theta(s_i+1) -
% Theta(s_i)) / ds. Closed: nodes s = 0 .. L - ds; open: s = 0 .. L (the
% finish node carries the last curvature). x, y re-integrated with the
% midpoint heading. Used by trackSpeedProxy and trackFeatureStats so that a
% generated course and a real 1 m library course are measured identically.
%
%   U = trackUniformMesh(track)          (ds_target default 1.0 m)
%   U: s, ds, kappa, x, y, heading, length, closed
if nargin < 2 || isempty(ds_target), ds_target = 1.0; end
s = track.s(:)'; k = track.kappa(:)'; L = track.length;
if track.closed
    d = [diff(s), L - s(end)];
    sb = [s, L]; tb = [0, cumsum(k .* d)];
else
    d = diff(s);
    sb = s; tb = [0, cumsum(k(1:end-1) .* d)];
end
[sb, iu] = unique(sb, 'stable'); tb = tb(iu);            % zero-length pieces
N = max(2, round(L / ds_target)); dsu = L / N;
su = (0:N) * dsu;
th = interp1(sb, tb, su, 'linear', 'extrap');
kap = diff(th) / dsu;
if track.closed
    U.s = su(1:N); U.kappa = kap; U.ds = dsu * ones(1, N);
else
    U.s = su; U.kappa = [kap, kap(end)]; U.ds = [dsu * ones(1, N), 0];
end
U.length = L; U.closed = logical(track.closed);
n = numel(U.s); x = zeros(1, n); y = zeros(1, n); h = zeros(1, n);
for i = 2:n
    dth = U.kappa(i-1) * U.ds(i-1);
    h(i) = h(i-1) + dth;
    x(i) = x(i-1) + U.ds(i-1) * cos(h(i-1) + dth / 2);
    y(i) = y(i-1) + U.ds(i-1) * sin(h(i-1) + dth / 2);
end
U.x = x; U.y = y; U.heading = h;
end
