function V_brake = backward_integration(track, V_limit, ggv, n_loops)
%BACKWARD_INTEGRATION Max speed profile achievable under full braking,
% worked backward from every point's cornering-speed limit (V_limit).
%
%   V_brake = backward_integration(track, V_limit, ggv, n_loops)
%
%   track   : struct from build_track.m, fields s, ds, kappa, closed (see
%             that file for the exact node/segment convention -- node i's
%             "next" node is i+1, wrapping to node 1 for closed tracks)
%   V_limit : cornering-only speed limit at each node (from apex_speeds.m)
%   ggv     : struct from build_ggv.m
%   n_loops : number of full backward passes around a CLOSED track (>=2
%             recommended so the wrap-around start/finish speed is self
%             -consistent); ignored (=1) for open tracks.
%
% For each node, moving backward (node i -> the point just before it),
% the max entry speed is capped by (a) that node's own cornering limit,
% and (b) how fast you could have been going and still braked down (with
% the reduced deceleration available at that speed and lateral demand,
% since you may also be turning) to the speed already found at the node
% ahead of you:
%   V(i)^2 = V(i+1)^2 + 2*ax_brake_avail*ds(i)
%
% WIRED TO THE TRUE SURFACE (2026-09-23): when ggv.surface is present
% (build_ggv.m's default), ax_brake_avail comes from
% sim/ggv_surface_lookup.m -- the 4-corner load-transfer braking limit
% solved at this exact (V, ay) state (see build_ggv_surface.m), instead
% of ggv_lookup.m's 1-D ax_brake_max(V) combined with combined_ax_limit.m's
% ellipse formula. (Equal left/right line pressure is modelled in the
% surface itself -- see sim/solve_ax_limits.m.) The ellipse fallback
% (ggv.surface absent, i.e. build_ggv.m was called with build_surface=false)
% is kept below.

% INTEGRATION SCHEME (2026-09-24, independent review R1-L12): Heun's
% predictor-corrector (trapezoidal in V^2) instead of explicit Euler --
% the deceleration is evaluated at BOTH ends of each segment (the far end
% at the predicted entry speed) and averaged, so the braking a car needs
% to hit the next node never exceeds the limit available at the segment
% start by the ~9% an Euler step allowed on a 1 m mesh. Each segment uses
% its own curvature kappa(i) at both ends (build_track.m's node/segment
% convention: node i's curvature applies to the segment i -> i+1).

N = numel(track.s);
V_brake = V_limit;
have_surface = isfield(ggv, 'surface') && ~isempty(ggv.surface);

if track.closed
    reps = max(n_loops, 2);
    order = N:-1:1;             % i=N uses ds(N) = closing segment back to node 1
else
    reps = 1;
    order = (N-1):-1:1;         % last node (finish) is not further brake-limited
end
nxt = [2:N, 1];                 % 1-indexed circular "next node"
kap = abs(track.kappa);

for r = 1:reps
    for i = order
        ds_i = track.ds(i);
        if ds_i <= 0, continue; end
        Vj = V_brake(nxt(i));
        a1 = brakeLimit(Vj, Vj^2 * kap(i));                    % at the exit end
        Vp = min(sqrt(Vj^2 + 2*a1*ds_i), V_limit(i));          % predicted entry speed
        a2 = brakeLimit(Vp, Vp^2 * kap(i));                    % at the entry end
        V_brake(i) = min(V_limit(i), sqrt(Vj^2 + (a1 + a2)*ds_i));
    end
end

    function ax_avail = brakeLimit(V, ay)
        if have_surface
            [~, ax_avail] = ggv_surface_lookup(V, ay, ggv.surface);
        else
            [ay_max_V, ~, ax_brake_V] = ggv_lookup(V, ggv);
            ax_avail = combined_ax_limit(abs(ax_brake_V), ay, ay_max_V, ggv.tire_ellipse_exp);
        end
    end
end
