function env = build_ggv_surface(veh, V_grid, n_ay, eng, ay_max_pure)
%BUILD_GGV_SURFACE Full G-G-V envelope SURFACE: max forward acceleration
% and max braking deceleration at every simultaneous (V, ay) grid point,
% re-solving the 4-corner load-transfer state AT that combined state
% (trail braking loading the front-outside tire, corner-exit squat, etc.)
% rather than combining two independently solved pure-axis limits with a
% friction-ellipse formula.
%
%   env = build_ggv_surface(veh, V_grid, n_ay)
%   V_grid : same speed grid as build_ggv.m, e.g. 0:0.25:45 [m/s]
%   n_ay   : number of ay samples per speed, spanning [0, ay_max_pure(V)]
%            (default 21)
%   eng    : OPTIONAL engine table (d.engine from solve_ax_limits.m on the
%            same V_grid) -- build_ggv.m passes it so the engine model is
%            evaluated once per build, not twice
%   ay_max_pure : OPTIONAL pure lateral limit on V_grid (solve_ay_limit.m),
%            passed by build_ggv.m so it is not solved twice
%
%   env.V           : 1 x nV speed grid (same as input)
%   env.ay_frac     : 1 x n_ay, ay as a FRACTION of that speed's pure
%                     lateral limit (shared across all V so the grid is
%                     rectangular); actual ay = ay_frac * ay_max_pure(V)
%   env.ay_max_pure : 1 x nV, the pure (ax=0) yaw-balanced lateral limit --
%                     identical to build_ggv.m's ay_max
%   env.ax_accel    : nV x n_ay, max forward acceleration [m/s^2] (>= 0)
%   env.ax_brake    : nV x n_ay, max braking deceleration MAGNITUDE
%                     [m/s^2] (>= 0 -- unlike build_ggv.m's signed
%                     ax_brake_max)
%   env.brake_hw_limited_front/_rear : nV x n_ay, brake hardware binding
%   env.brake_hw_axle_force_N        : [front rear] hardware caps [N]
%
% PHYSICS: every grid point is solved by sim/solve_ax_limits.m -- the
% same kernel build_ggv.m uses at ay = 0, so the surface's ay_frac = 0
% column and the 1-D envelope agree exactly by construction. That kernel
% applies the friction ellipse per AXLE, with each axle's lateral load
% fixed by yaw-moment equilibrium, the differential on the driven axle,
% the fixed brake bias and brake hardware caps, drag/rolling resistance and
% rotating inertia -- see its header. REWRITTEN 2026-09-24 (solver code
% review findings L2/L4/L14): the previous per-point fixed-point loops used
% a vehicle-level ellipse ratio r = |ay|/sum(Fy peaks)/m and a braking
% iteration that never converged when the rear axle limited (10 iterations
% here vs 15 in build_ggv.m landed on opposite sides of a 2-cycle: up to
% 4.3% mismatch at ay = 0). The whole grid is now one vectorized call.
%
% See also: build_ggv.m, solve_ax_limits.m, solve_ay_limit.m,
% ggv_surface_lookup.m, export_ggv_surface.m, plot_ggv_surface.m.

if nargin < 3 || isempty(n_ay), n_ay = 21; end
if nargin < 4, eng = []; end
if nargin < 5, ay_max_pure = []; end

env = struct();
env.V           = V_grid(:)';
env.ay_frac     = linspace(0, 1, n_ay);
if isempty(ay_max_pure)
    env.ay_max_pure = solve_ay_limit(veh, env.V);
else
    env.ay_max_pure = ay_max_pure(:)';
end

[AYF, VV] = meshgrid(env.ay_frac, env.V);          % nV x n_ay
AY = AYF .* repmat(env.ay_max_pure(:), 1, n_ay);
[ax_acc, ax_brk, d] = solve_ax_limits(veh, VV, AY, eng);

env.ax_accel = ax_acc;
env.ax_brake = ax_brk;
env.brake_hw_limited_front = d.brake_hw_limited_front;
env.brake_hw_limited_rear  = d.brake_hw_limited_rear;
env.brake_hw_axle_force_N  = d.brake_hw_axle_force_N;

end
