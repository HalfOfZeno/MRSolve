function [x, y, dx, dy, ddx, ddy] = catmull_rom_closed(wp_x, wp_y, samples_per_seg)
%CATMULL_ROM_CLOSED Sample a closed (looping) Catmull-Rom spline through
% waypoints (wp_x, wp_y) (each a 1xN vector, N>=4 recommended), returning
% a dense set of points that trace a smooth closed curve visiting every
% waypoint in order and returning exactly to the first one.
%
%   [x, y] = catmull_rom_closed(wp_x, wp_y, samples_per_seg)
%   [x, y, dx, dy, ddx, ddy] = catmull_rom_closed(...)
%   Optional outputs: first and second derivatives with respect to the
%   spline parameter (one unit per waypoint segment), so callers can take
%   curvature ANALYTICALLY, kappa = (x'y'' - y'x'')/|r'|^3, instead of by
%   finite differences of the sampled polyline (which produces spikes at
%   the samples -- independent review R3-L2).
%
% Uses the standard uniform Catmull-Rom cubic Hermite basis (tau=0.5),
% with the two neighboring waypoints wrapping modulo N so the tangent at
% every waypoint -- including the first and last -- is well-defined and
% the curve closes with continuous position AND tangent (no visible seam).
% (Curvature is continuous inside each segment and may step at the
% waypoints, where the second derivative of a C1 spline can jump.)
%
% Vectorised; no toolbox required.

n = numel(wp_x);
if n < 4
    error('catmull_rom_closed:tooFewPoints', 'Need at least 4 waypoints, got %d.', n);
end
wp_x = wp_x(:)';  wp_y = wp_y(:)';
i   = 1:n;
im1 = mod(i-2, n) + 1;  ip1 = mod(i, n) + 1;  ip2 = mod(i+1, n) + 1;
t   = (0:samples_per_seg-1)' / samples_per_seg;      % samples_per_seg x 1
% basis weights (rows: parameter samples) and their t-derivatives
B   = [-0.5*t.^3 + t.^2 - 0.5*t,  1.5*t.^3 - 2.5*t.^2 + 1,  -1.5*t.^3 + 2*t.^2 + 0.5*t,  0.5*t.^3 - 0.5*t.^2];
dB  = [-1.5*t.^2 + 2*t - 0.5,     4.5*t.^2 - 5*t,           -4.5*t.^2 + 4*t + 0.5,       1.5*t.^2 - t];
ddB = [-3*t + 2,                  9*t - 5,                  -9*t + 4,                    3*t - 1];
Px = [wp_x(im1); wp_x(i); wp_x(ip1); wp_x(ip2)];     % 4 x n control points per segment
Py = [wp_y(im1); wp_y(i); wp_y(ip1); wp_y(ip2)];
x   = reshape(B * Px, 1, []);    y   = reshape(B * Py, 1, []);
dx  = reshape(dB * Px, 1, []);   dy  = reshape(dB * Py, 1, []);
ddx = reshape(ddB * Px, 1, []);  ddy = reshape(ddB * Py, 1, []);
end
