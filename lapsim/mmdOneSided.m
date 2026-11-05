function o = mmdOneSided(car, V, coarse)
%MMDONESIDED Half-plane yaw-moment-diagram grid (3 Nov 2026): beta -2:1:10 deg and 14 steer points from -dmax to +1 deg,
% where dmax is yawMomentDiagram's own steer span. A laterally symmetric car has the same trimmed limit in either turn
% direction, so this returns the full-grid ayMaxTrim_g (checked on MR002E: 1.5186 g both ways) at ~35 % of the cost.
dmax = min(40, max(12, ceil(1.25 * rad2deg(car.geometry.wheelbase_m * 2 * 9.81 / V^2))));
% 5 Nov 2026 (MR002F): the grids below were not converged (MR002E 1.700 g / r21 1.591 g on the fine one-sided grid,
% direct trim solves 1.705 / 1.694 g): every caller now gets the grid-free trim solve (yawMomentDiagram opts.trimSolve).
% car.sim.mmdGrid = true restores the old grids for regression comparisons.
if ~getfield_or(getfield_or(car, 'sim', struct()), 'mmdGrid', false)
    o = struct('trimSolve', true, 'dmax', max(dmax, 20), 'side', -1); return
end
if nargin >= 3 && coarse   % search grid (bestArbMMM): beta step 2 deg, 10 steer points (~40 % of the solves); final values use the fine grid
    o = struct('beta_deg', -2:2:10, 'delta_deg', linspace(-dmax, 1, 10));
else
    o = struct('beta_deg', -2:1:10, 'delta_deg', linspace(-dmax, 1, 14));
end
end
