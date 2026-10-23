function ax_avail = combined_ax_limit(ax_straight_mag, ay_demand, ay_max, n)
%COMBINED_AX_LIMIT Friction-ellipse coupling between the longitudinal
% grip/thrust budget used purely straight-line (ax_straight_mag, a
% MAGNITUDE, i.e. always >= 0) and a simultaneous lateral (cornering)
% demand ay_demand, given the car's max lateral capability ay_max.
%
%   (ax/ax_straight_mag)^n + (ay/ay_max)^n = 1   [classic n=2 friction ellipse]
%
%   ax_avail = ax_straight_mag * (1 - (ay_demand/ay_max)^n)^(1/n)
%
% Returns a non-negative magnitude; caller re-applies the sign
% (accelerating vs braking).

if nargin < 4, n = 2; end
r = min(abs(ay_demand) ./ max(ay_max, eps), 1);
ax_avail = ax_straight_mag .* real((1 - r.^n).^(1/n));
ax_avail = max(ax_avail, 0);
end
