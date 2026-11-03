function o = mmdOneSided(car, V, coarse)
%MMDONESIDED Half-plane yaw-moment-diagram grid (3 Nov 2026): beta -2:1:10 deg and 14 steer points from -dmax to +1 deg,
% where dmax is yawMomentDiagram's own steer span. A laterally symmetric car has the same trimmed limit in either turn
% direction, so this returns the full-grid ayMaxTrim_g (checked on MR002E: 1.5186 g both ways) at ~35 % of the cost.
dmax = min(40, max(12, ceil(1.25 * rad2deg(car.geometry.wheelbase_m * 2 * 9.81 / V^2))));
if nargin >= 3 && coarse   % search grid (bestArbMMM): beta step 2 deg, 10 steer points (~40 % of the solves); final values use the fine grid
    o = struct('beta_deg', -2:2:10, 'delta_deg', linspace(-dmax, 1, 10));
else
    o = struct('beta_deg', -2:1:10, 'delta_deg', linspace(-dmax, 1, 14));
end
end
