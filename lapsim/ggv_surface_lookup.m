function [ax_accel_avail, ax_brake_avail] = ggv_surface_lookup(V, ay_actual, env)
%GGV_SURFACE_LOOKUP Interpolate the true simultaneous-load-transfer GGV
% envelope surface (build_ggv_surface.m) at an arbitrary (V, ay) query
% point -- the 2-D-lookup counterpart to ggv_lookup.m's 1-D lookup into
% build_ggv.m's ellipse-formula envelope.
%
%   [ax_accel_avail, ax_brake_avail] = ggv_surface_lookup(V, ay_actual, env)
%
%   V         : speed [m/s] (scalar or vector)
%   ay_actual : lateral acceleration MAGNITUDE at this query point [m/s^2]
%               (sign doesn't matter -- build_ggv_surface.m built the
%               surface symmetric left/right, same convention ggv_lookup.m
%               and accel_ax_limit.m already use)
%   env       : struct from build_ggv_surface.m (fields V, ay_frac,
%               ay_max_pure, ax_accel, ax_brake), or ggv.surface if it was
%               built via build_ggv.m's default build_surface=true path
%
%   ax_accel_avail, ax_brake_avail : nonnegative magnitudes [m/s^2] -- the
%       max forward-acceleration and max braking-deceleration this
%       vehicle can ACTUALLY achieve at this exact simultaneous (V, ay)
%       state (the 4-corner load-transfer limits, solved AT that state
%       by sim/solve_ax_limits.m when the surface was built -- see build_ggv_surface.m
%       -- rather than combining two INDEPENDENTLY-solved single-axis
%       limits via combined_ax_limit.m's ellipse formula).
%
% USED BY: accel_ax_limit.m, backward_integration.m, lap_sim.m (throttle/
% brake utilisation) and plot_gg_diagram.m, whenever ggv.surface is
% present (build_ggv.m's default). demo_ggv_surface.m quantifies how far
% the older ellipse-formula combination of the pure-axis limits is from
% this surface.
%
% METHOD: env.ay_frac is a NORMALIZED lateral-demand axis (ay actual =
% ay_frac * ay_max_pure(V)), shared across every speed so the stored grid
% is rectangular even though the physical ay it represents scales with V.
% So a query in physical (V, ay_actual) units needs two steps: (1) 1-D
% interpolate env.ay_max_pure at V to convert ay_actual into this query's
% ay_frac, then (2) a single 2-D linear interpolation of the (V, ay_frac)
% grid. Both axes are clamped into the surface's built range first
% (matching ggv_lookup.m's clamp-then-interp pattern) so a lap that
% numerically just barely exceeds the grid at its edge returns the
% boundary value instead of NaN from extrapolation.

V = min(max(V, env.V(1)), env.V(end));
nV = numel(env.V);  nA = numel(env.ay_frac);

% bilinear interpolation by direct indexing -- this is called twice per
% track node per integration pass, and interp1/interp2's input validation
% dominated lap_sim.m's run time (2026-09-24, review R1 efficiency). The
% grids are uniform (build_ggv_surface.m: V_grid and linspace), which is
% checked; a non-uniform grid falls back to interp1/interp2.
dV = (env.V(end) - env.V(1)) / max(nV - 1, 1);
uniformV = nV > 1 && max(abs(diff(env.V) - dV)) <= 1e-9 * max(1, abs(dV));
if uniformV
    fv = (V - env.V(1)) / dV;
    iv = min(floor(fv), nV - 2);  tv = fv - iv;  iv = iv + 1;   % 1-based lower index
    ay_max_pure_here = env.ay_max_pure(iv) .* (1 - tv) + env.ay_max_pure(iv + 1) .* tv;
else
    ay_max_pure_here = interp1(env.V, env.ay_max_pure, V, 'linear', 'extrap');
end
ay_frac_q = min(abs(ay_actual) ./ max(ay_max_pure_here, eps), 1);

uniformA = nA > 1 && abs(env.ay_frac(1)) <= 1e-12 && abs(env.ay_frac(end) - 1) <= 1e-12 && ...
    max(abs(diff(env.ay_frac) - 1 / (nA - 1))) <= 1e-9;
if uniformV && uniformA
    fa = ay_frac_q * (nA - 1);                 % ay_frac = linspace(0, 1, nA)
    ia = min(floor(fa), nA - 2);  ta = fa - ia;  ia = ia + 1;
    k00 = iv + (ia - 1) * nV;                   % linear indices into nV x nA
    w00 = (1 - tv) .* (1 - ta);  w10 = tv .* (1 - ta);  w01 = (1 - tv) .* ta;  w11 = tv .* ta;
    A = env.ax_accel;  B = env.ax_brake;
    ax_accel_avail = w00 .* A(k00) + w10 .* A(k00 + 1) + w01 .* A(k00 + nV) + w11 .* A(k00 + nV + 1);
    ax_brake_avail = w00 .* B(k00) + w10 .* B(k00 + 1) + w01 .* B(k00 + nV) + w11 .* B(k00 + nV + 1);
else
    ax_accel_avail = interp2(env.ay_frac, env.V(:), env.ax_accel, ay_frac_q, V, 'linear');
    ax_brake_avail = interp2(env.ay_frac, env.V(:), env.ax_brake, ay_frac_q, V, 'linear');
end

% (accel may be negative where the car cannot hold speed -- a coast-down;
% braking capability is a magnitude)
ax_brake_avail = max(ax_brake_avail, 0);

end
