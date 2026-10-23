function [V_final, gear, rpm] = forward_integration(track, V_brake, ggv, veh, n_loops, V_start)
%FORWARD_INTEGRATION Couple engine/traction-limited acceleration with the
% braking-limited profile (V_brake) to get the final continuous speed
% trace V(s): V_final(s) = min(V_brake(s), what traction/engine can
% actually accelerate up to from the node behind it).
%
%   [V_final, gear, rpm] = forward_integration(track, V_brake, ggv, veh, n_loops, V_start)
%
%   V_start : speed at node 1 (e.g. 0 for a standing start in the
%             Acceleration event; ignored/overwritten for closed tracks,
%             where node 1's speed is solved self-consistently instead)
%
% The per-node acceleration limit is computed by accel_ax_limit.m, which
% -- unlike a plain GGV-table lookup -- accounts for the differential's
% torque-split behavior between the two driven wheels under the node's
% ACTUAL lateral load transfer (see accel_ax_limit.m and
% driveline/differential_axle_force.m). This is what makes an open vs.
% locked vs. limited-slip differential actually show up in simulated
% corner-exit acceleration and lap time.

% INTEGRATION SCHEME (2026-09-24, independent review R1-L12): Heun's
% predictor-corrector (trapezoidal in V^2): the available acceleration is
% evaluated at the segment start AND at the predicted end state and
% averaged, instead of explicit Euler from the start only (which let the
% end-of-segment acceleration exceed the (V, ay) limit by up to ~9% on a
% 1 m mesh). Both ends use the segment's own curvature kappa(h).

N = numel(track.s);
V_final = V_brake;

if nargin < 6 || isempty(V_start)
    V_start = V_brake(1);
end

prv = [N, 1:N-1];               % 1-indexed circular "previous node"
kap = abs(track.kappa);

if track.closed
    reps = max(n_loops, 2);
    order = 1:N;
else
    reps = 1;
    V_final(1) = min(V_brake(1), V_start);
    order = 2:N;
end

for r = 1:reps
    for i = order
        h = prv(i);
        ds_i = track.ds(h);
        if ds_i <= 0, continue; end
        Vh = V_final(h);
        a1 = accel_ax_limit(Vh, Vh^2 * kap(h), veh, ggv);
        Vp = min(sqrt(max(Vh^2 + 2*a1*ds_i, 0)), V_brake(i));  % predicted end speed
        a2 = accel_ax_limit(Vp, Vp^2 * kap(h), veh, ggv);
        V_final(i) = min(V_brake(i), sqrt(max(Vh^2 + (a1 + a2)*ds_i, 0)));   % a < 0: coast-down
    end
end

% --- Recover gear/RPM telemetry for the final speed trace ---
[~, rpm, gear] = wheel_force_at_speed(V_final, veh.engine, veh.driveline, veh.wheel_radius);

end
