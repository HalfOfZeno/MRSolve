function res = lap_sim(track, veh, ggv, n_loops)
%LAP_SIM Full quasi-steady-state point-mass lap simulation.
%
%   res = lap_sim(track, veh, ggv, n_loops)
%
%   track   : struct from build_track.m / tracks_fsae.m
%   veh     : struct from build_vehicle.m
%   ggv     : struct from build_ggv.m (build it once per vehicle and
%             reuse across events/tracks to save time)
%   n_loops : backward/forward convergence passes for CLOSED tracks
%             (default 3; ignored for open tracks)
%
% Implements the 5-step method described in the project brief:
%   1. GGV envelope            -> build_ggv.m (passed in)
%   2. Corner apex speeds      -> apex_speeds.m
%   3. Backward integration    -> backward_integration.m
%   4. Forward integration     -> forward_integration.m
%   5. Envelope coupling       -> min(...) is applied inside steps 3-4
%
% Returns res with distance-based telemetry: s, V, t (cumulative time),
% lat_g, long_g, ax, throttle (0-1), brake (0-1), rpm, gear, Fz_front,
% Fz_rear, plus scalars res.lap_time, res.top_speed and res.length (the
% timed distance: track length minus any untimed staging).
%
% TIMED SECTION: if the track carries track.timing_start_s (the
% Acceleration event: car staged 0.30 m behind the starting line, D.9.2.3),
% res.lap_time is measured from that distance to the end of the track, and
% res.t_timing_start records when the car crossed it; res.t stays the
% time since the car started moving (added 2026-09-24, finding L5).
%
% throttle / brake (0-1) are utilisation proxies: the node's ax divided by
% the most the car could do at that node's SPEED AND lateral acceleration
% (the (V, ay) surface when ggv.surface exists -- before 2026-09-24 the
% pure-longitudinal limit was used, which reads low at corner exits).

if nargin < 4 || isempty(n_loops), n_loops = 3; end

N = numel(track.s);

V_cap = ggv.V(end);
% Node i joins the segment ARRIVING at it (curvature kappa(i-1)) and the
% one LEAVING it (kappa(i)), so its cornering limit must respect both:
% using kappa(i) alone let the car accelerate along the last segment of
% every corner (whose end node lies on the straight, kappa = 0) past its
% lateral limit -- first-order mesh error, ~0.2% optimistic at 1 m
% (2026-09-24, independent review R2-L1). With the adjacent-curvature
% limit the lap time is essentially mesh-independent.
kap = abs(track.kappa);
if track.closed
    kap_in = kap([N, 1:N-1]);
else
    kap_in = [kap(1), kap(1:N-1)];
end
V_limit = apex_speeds(max(kap, kap_in), ggv, V_cap);
V_brake = backward_integration(track, V_limit, ggv, n_loops);

if track.closed
    V_start = V_brake(1);
else
    V_start = 0; % standing start (Acceleration event)
end
[V_final, gear, rpm] = forward_integration(track, V_brake, ggv, veh, n_loops, V_start);

% --- Distance-based telemetry ---
res = struct();
res.s = track.s;
res.V = V_final;
res.rpm = rpm;
res.gear = gear;

if track.closed
    j_next = [2:N, 1];
    seg = 1:N;
else
    j_next = [2:N, N];
    seg = 1:(N-1);
end
ds_all = track.ds;
ax = zeros(1, N);
dt = zeros(1, N);
ok = seg(ds_all(seg) > 0);
ax(ok) = (V_final(j_next(ok)).^2 - V_final(ok).^2) ./ (2 * ds_all(ok));
dt(ok) = ds_all(ok) ./ max(0.5 * (V_final(ok) + V_final(j_next(ok))), 0.1);
ay = V_final.^2 .* track.kappa;      % signed lateral acceleration [m/s^2]

res.ax = ax;
res.long_g = ax / 9.81;
res.lat_g = ay / 9.81;
res.dt = dt;   % per-node segment duration (node i -> next(i)); length N,
               % last entry is the wrap segment for closed tracks and 0
               % for the final (unused) node of an open track

res.t = [0, cumsum(dt(1:N-1))];
res.lap_time = sum(dt);
res.length = track.length;
res.t_timing_start = 0;
if ~track.closed && isfield(track, 'timing_start_s') && ~isempty(track.timing_start_s) && track.timing_start_s > 0
    res.t_timing_start = interp1(track.s, res.t, track.timing_start_s);
    res.lap_time = res.lap_time - res.t_timing_start;
    res.timing_start_s = track.timing_start_s;
    res.length = track.length - track.timing_start_s;    % the TIMED distance
end
res.top_speed = max(V_final);
if res.top_speed >= V_cap - 1e-6
    warning('lap_sim:speedCap', ['Speed reached the top of the GGV speed grid (%.1f m/s) -- the car may be ', ...
        'faster than the envelope covers; extend V_grid in build_ggv.'], V_cap);
end

% --- Throttle / brake proxy (0-1), and 4-corner vertical loads ---
% four_corner_loads.m applies the longitudinal front/rear transfer AND the
% lateral left/right transfer at each node's actual ax and signed ay; ax is
% passed to aero_forces.m so pitch-sensitive aero (if enabled) matches what
% the solver used at that node.
[Fdown, ~, ~, copN] = aero_converged(veh, V_final, ax);     % ride-height-converged (14 Oct 2026)
vehN = veh; vehN.aero.CoP_front_frac = copN;
[Fz_FL, Fz_FR, Fz_RL, Fz_RR] = four_corner_loads(vehN, ax, ay, Fdown);

if isfield(ggv, 'surface') && ~isempty(ggv.surface)
    [ax_acc_avail, ax_brk_avail] = ggv_surface_lookup(V_final, ay, ggv.surface);
else
    [~, ax_acc_avail, ax_brk_avail] = ggv_lookup(V_final, ggv);
    ax_brk_avail = abs(ax_brk_avail);
end
throttle = min(max(ax ./ max(ax_acc_avail, eps), 0), 1);
brake    = min(max(-ax ./ max(ax_brk_avail, eps), 0), 1);

res.throttle = throttle;
res.brake = brake;
res.Fz_FL = Fz_FL; res.Fz_FR = Fz_FR;
res.Fz_RL = Fz_RL; res.Fz_RR = Fz_RR;
res.Fz_front = Fz_FL + Fz_FR;
res.Fz_rear  = Fz_RL + Fz_RR;

end
