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

% GEARSHIFT TORQUE CUT (25 Oct 2026): the optimally-shifted driver still
% loses veh.driveline.shift_cut_s of thrust at every upshift (the transient
% model already did; the QSS shifted instantaneously, which made Acceleration
% ~0.2-0.3 s optimistic). While a cut is pending the car coasts against drag
% and rolling resistance only; the cut is only charged where the car is
% engine / traction limited (V_final < V_brake), never inside a braking zone.
% Shifts are COUNTED on the held-gear schedule with hysteresis
% (shift_schedule.m: upshift above V_up(g), downshift only below
% hyst*V_up(g-1)), not on wheel_force_at_speed's per-node optimum: the cut
% itself drops the speed a little, and a memoryless gear choice then
% re-triggered the same shift node after node (43 upshifts in a 75 m
% Acceleration run). The FORCE still comes from the per-node optimum
% (identical where the two gears' curves cross).
tCut = getfield_or(veh.driveline, 'shift_cut_s', 0);
if ~getfield_or(veh.driveline, 'shiftCutInQSS', true), tCut = 0; end
m = veh.mass_total; Crr = getfield_or(veh, 'rolling_resistance_coeff', 0);
S = shift_schedule(veh.engine, veh.driveline, veh.wheel_radius);
gearPrev = NaN; cutLeft = 0;
for r = 1:reps
    cutLeft = 0; gearPrev = NaN;
    for i = order
        h = prv(i);
        ds_i = track.ds(h);
        if ds_i <= 0, continue; end
        Vh = V_final(h);
        a1 = accel_ax_limit(Vh, Vh^2 * kap(h), veh, ggv);
        Vp = min(sqrt(max(Vh^2 + 2*a1*ds_i, 0)), V_brake(i));  % predicted end speed
        a2 = accel_ax_limit(Vp, Vp^2 * kap(h), veh, ggv);
        aFull = (a1 + a2) / 2;
        if tCut > 0
            gH = S.step(gearPrev, Vh);
            if isfinite(gearPrev) && gH > gearPrev && aFull > 0, cutLeft = cutLeft + tCut * (gH - gearPrev); end   % upshift(s) entering this node
            gearPrev = gH;
            if cutLeft > 0 && aFull > 0
                dtSeg = ds_i / max(Vh, 0.5);
                f = min(1, cutLeft / dtSeg);                      % share of the segment spent with the torque cut
                cutLeft = max(0, cutLeft - dtSeg);
                [Fdown, Fdrag] = aero_converged(veh, Vh, 0);
                aCoast = -(Fdrag + Crr * (m * 9.81 + Fdown)) / m;
                aFull = f * aCoast + (1 - f) * aFull;
            end
        end
        V_final(i) = min(V_brake(i), sqrt(max(Vh^2 + 2*aFull*ds_i, 0)));   % a < 0: coast-down
    end
end

% --- Recover gear/RPM telemetry for the final speed trace ---
% Held-gear schedule (no chatter); launch-clutch slip keeps launch_rpm.
[~, rpmOpt, ~, slipping] = wheel_force_at_speed(V_final, veh.engine, veh.driveline, veh.wheel_radius);
gear = S.trace(V_final, track.closed);
rpm  = S.rpm(V_final, gear);
rpm(slipping) = rpmOpt(slipping);

end
