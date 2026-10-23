function ax_avail = accel_ax_limit(V, ay_demand, veh, ggv)
%ACCEL_AX_LIMIT Forward-acceleration limit at a track node, accounting for
%engine/driveline thrust, REAL per-corner tire loads under the current
%lateral demand (lateral load transfer), the differential's torque-split
%behavior between the two driven wheels, and the friction-ellipse
%coupling to that same lateral demand.
%
%   ax_avail = accel_ax_limit(V, ay_demand, veh, ggv)
%
%   V         : speed at this node [m/s]
%   ay_demand : signed or unsigned lateral acceleration at this node
%               [m/s^2] (only magnitude matters here)
%   veh       : vehicle struct from build_vehicle.m
%   ggv       : struct from build_ggv.m (its .surface when present;
%               otherwise ay_max(V) for the fallback below)
%
% Used by forward_integration.m in place of a plain GGV-table lookup for
% the acceleration branch (braking is handled in backward_integration.m;
% its equal-line-pressure limit lives in sim/solve_ax_limits.m).
%
% WHY A SEPARATE FUNCTION FROM build_ggv.m's ax_accel_max(V): that GGV
% field is built at ay=0 (pure straight-line acceleration, symmetric
% left/right tire loads), which is exactly where the choice of
% differential barely matters -- both driven wheels see equal grip, so
% 2*min(...), sum(...), and the LSD formula in differential_axle_force.m
% all agree. The whole point of a differential shows up only when
% lateral load transfer makes the two driven wheels' grip UNEQUAL, i.e.
% cornering while accelerating (corner exit) -- so this function
% recomputes the axle traction limit AT THE NODE'S ACTUAL ay, using the
% same four_corner_loads.m used everywhere else in this codebase for
% load transfer, then applies differential_axle_force.m to combine the
% two wheels' individual capacities the way the chosen diff actually
% would. ggv.ax_accel_max(V) itself is left untouched and still reported
% in G-G diagrams as the idealized (diff-agnostic, ay=0) reference.
%
% SIMPLIFICATIONS: per-tire longitudinal capacity here still comes from
% tire_peak_forces(Fz, tire) independent of that SAME tire's own lateral
% force demand (no per-tire combined-slip coupling -- consistent with
% the rest of this codebase, which applies the friction-ellipse coupling
% once at the vehicle/axle level, not per tire).
%
% WIRED TO THE TRUE SURFACE (2026-09-23): when ggv.surface is present
% (build_ggv.m's default), this function now defers to
% sim/ggv_surface_lookup.m -- the 4-corner load-transfer limit re-solved
% AT this (V, ay) state by sim/solve_ax_limits.m, differential-aware (see
% build_ggv_surface.m), and NOT shrinking the ENGINE ceiling under lateral
% load (engine torque does not depend on lateral tyre load; the fallback
% below applies the ellipse to the tyre-limited term only).
% The fallback branch below is kept for callers that pass
% build_surface=false to build_ggv.m; since 2026-09-24 the surface costs
% about as much as the 1-D envelope, so every shipped caller builds it.

if isfield(ggv, 'surface') && ~isempty(ggv.surface)
    ax_avail = ggv_surface_lookup(V, ay_demand, ggv.surface);
    return
end

% ---- Fallback: ellipse-formula approximation (build_surface=false) ----
% Same ingredients as sim/solve_ax_limits.m (4-corner loads at this ay,
% static camber, differential, drag + rolling resistance, rotating inertia)
% but with the vehicle-level friction ellipse instead of the per-axle
% yaw-balanced one. REVISED 2026-09-24 (solver code review): the squat
% load transfer is found by a short fixed-point iteration at the ax the
% car actually achieves (slope ~ mu*h/L ~ 0.25, so 4 passes are within
% ~0.5%; the old ax = 0 loads made Accel ~5% slow), the ellipse shrinks
% only the TYRE-limited term (engine torque does not depend on lateral
% tyre load), and rolling resistance / rotating inertia match the kernel.
m   = veh.mass_total;
r   = veh.wheel_radius;
Crr = getfield_or(veh, 'rolling_resistance_coeff', 0);
Iw  = getfield_or(veh, 'wheel_inertia_kgm2', 0);
Ie  = getfield_or(veh.driveline, 'crank_inertia_kgm2', 0);
[Fdown, Fdrag] = aero_converged(veh, V, 0);               % ride-height-converged (14 Oct 2026)
Fres = Fdrag + Crr * (m * 9.81 + Fdown);

dt   = veh.driveline.diff_type;
tbr  = veh.driveline.diff_torque_bias_ratio;
layout = lower(veh.drive_layout);
nUndriven = 2 * ~strcmp(layout, 'awd');
if ~any(strcmp(layout, {'rwd', 'fwd', 'awd'}))
    error('accel_ax_limit:unknownDriveLayout', ...
        'Unknown veh.drive_layout ''%s''.', veh.drive_layout);
end
[Fx_engine, ~, gear, slipping] = wheel_force_at_speed(V, veh.engine, veh.driveline, r);
mEngEq = veh.driveline.driveline_efficiency * Ie * (gear_total_ratio(gear, veh.driveline) / r).^2 .* ~slipping;
ax_engine = (Fx_engine - Fres) ./ (m + 4 * Iw / r^2 + mEngEq);   % < 0 above terminal speed (coast-down)

ax_tyre = zeros(size(V));
for pass = 1:4
    [Fz_FL, Fz_FR, Fz_RL, Fz_RR] = four_corner_loads(veh, min(ax_tyre, ax_engine), ay_demand, Fdown);
    [~, Fx_FL_max] = tire_peak_forces(Fz_FL, veh.tire);
    [~, Fx_FR_max] = tire_peak_forces(Fz_FR, veh.tire);
    [~, Fx_RL_max] = tire_peak_forces(Fz_RL, veh.tire);
    [~, Fx_RR_max] = tire_peak_forces(Fz_RR, veh.tire);
    switch layout
        case 'rwd', Fx_traction = differential_axle_force(Fx_RL_max, Fx_RR_max, dt, tbr);
        case 'fwd', Fx_traction = differential_axle_force(Fx_FL_max, Fx_FR_max, dt, tbr);
        otherwise   % AWD: front and rear diffs independent (no centre-diff split modelled)
            Fx_traction = differential_axle_force(Fx_FL_max, Fx_FR_max, dt, tbr) + ...
                          differential_axle_force(Fx_RL_max, Fx_RR_max, dt, tbr);
    end
    ax_tyre = max((Fx_traction - Fres) ./ (m + nUndriven * Iw / r^2), 0);
end

[ay_max, ~, ~] = ggv_lookup(V, ggv);
ax_avail = min(combined_ax_limit(ax_tyre, ay_demand, ay_max, veh.tire.ellipse_exp), ax_engine);

end
