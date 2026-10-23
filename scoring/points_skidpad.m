function out = points_skidpad(res, bench)
%POINTS_SKIDPAD FSAE Skidpad Event (D.10) points score.
%
% This codebase's tracks_fsae().skidpad models ONE steady-state constant
% -radius circle lap (see that file's header). That simplification is now
% GROUNDED in the actual rule text, verified 2026-09-23 by direct visual
% read of FSAE Rules 2027 V1.0 pp.137-139 (Google Drive: FSAE -> 01 Rules & Compliance),
% not just asserted:
%   D.10.1.1     : figure-eight of two tangent circles, inner dia 15.25 m,
%                  outer dia 21.25 m, 3.0 m driving path
%   D.10.2.3.b/c : lap 1 (right circle) is an UNTIMED entry/settling lap;
%                  lap 2 (right circle) IS timed -> "Right Lap Time"
%   D.10.2.3.d/e : lap 3 (left circle) is an UNTIMED transition lap; lap 4
%                  (left circle) IS timed -> "Left Lap Time"
%   D.10.4.1     : Corrected Time = (Right Lap Time + Left Lap Time)/2 + (DOO*0.125)
%
% So BOTH timed laps are already-settled, steady-state constant-radius
% circle laps of the SAME radius -- exactly what this model computes.
% Because the vehicle model has no left/right asymmetry anywhere (lateral
% accel is computed as ay = V^2*|kappa|, direction-agnostic; no
% asymmetric diff preload, camber, or toe is modeled), a right-circle lap
% and a left-circle lap of that radius are mathematically identical here,
% so Right Lap Time == Left Lap Time == res.lap_time and (Right+Left)/2
% collapses to res.lap_time exactly. This is not an approximation FOR
% THIS MODEL -- it would only become one if the vehicle model grew a
% genuine left/right asymmetry.
%   D.10.3.1 : DOO (cones, incl. entry/exit gates) = 0.125 s penalty each
%   D.10.3.2 : OC = DNF for that run
%   D.10.4.1 : Tmax = 125% * Tmin
%   D.10.4.2/3 : Score = 71.5*[(Tmax/Tyour)^2-1]/[(Tmax/Tmin)^2-1] + 3.5 if
%                Tyour < Tmax, else Score = 3.5. Max 75.
%
%   out = points_skidpad(res, bench)
%   res   : output of lap_sim.m for tracks_fsae().skidpad
%   bench : OPTIONAL, bench.Tmin (D.10.4.1) and bench.DOO (default 0)

if nargin < 2, bench = []; end
out = struct();
out.T_right = res.lap_time;
out.T_left  = res.lap_time; % identical by this model's L/R symmetry, see header
if isfield(bench, 'DOO') && ~isempty(bench.DOO)
    out.DOO = bench.DOO;
else
    out.DOO = 0;
end
out.T_corrected = (out.T_right + out.T_left)/2 + out.DOO*0.125; % D.10.4.1

if isempty(bench) || ~isfield(bench, 'Tmin') || isempty(bench.Tmin)
    out.Tmax = [];
    out.Score = [];
    out.note = 'Supply bench.Tmin (best Corrected Time at the event, D.10.4.1) to compute a Score.';
    return
end

% Tmin is the lowest Corrected Time of ANY team -- including this one -- so
% a simulated time that beats bench.Tmin becomes Tmin itself and scores
% the event maximum (2026-09-24, review R1-L2: it used to score >100%).
out.Tmin = min(bench.Tmin, out.T_corrected); % D.10.4.1
out.Tmax = 1.25 * out.Tmin; % D.10.4.1
out.Score = time_score_quadratic(out.T_corrected, out.Tmin, out.Tmax, 71.5, 3.5); % D.10.4.2/3

end
