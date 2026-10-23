function out = points_acceleration(res, bench)
%POINTS_ACCELERATION FSAE Acceleration Event (D.9) points score from a
% simulated standing-start run (tracks_fsae().accel, timed over the 75 m
% from the starting line), using the
% launch-phase model in driveline/wheel_force_at_speed.m (2026-09-23).
%
% Rule citations verified 2026-09-23 by direct visual read of FSAE Rules
% 2027 V1.0 pp.136-137 (Google Drive: FSAE -> 01 Rules & Compliance):
%   D.9.2.3.c/d : timing starts when the vehicle crosses the start line
%                 and ends at the finish line -- NOT at a green-flag/
%                 reaction-time signal, so NO driver-reaction-time term
%                 belongs in this model. The car is staged 0.30 m behind
%                 the line (D.9.2.3.a) and so crosses it already rolling
%                 (~2.7 m/s): tracks_fsae().accel is 75.30 m long with
%                 timing_start_s = 0.30, and lap_sim.m times only the 75 m
%                 from the line (FIX 2026-09-24, solver code review L5 --
%                 the untimed roll-up is worth ~0.2 s, ~5%, not the ~0.4%
%                 a distance ratio suggests).
%   D.9.3.1     : DOO (cones, including entry/exit gates) = 2 s penalty each
%   D.9.3.2     : OC (off course) = DNF for that run (not modeled as a
%                 partial penalty -- a DNF run has no Corrected Time)
%   D.9.4.1     : Corrected Time = Run Time + (DOO*2); Tmax = 150%*Tmin
%   D.9.4.2/3   : Score = 95.5*[(Tmax/Tyour-1)/(Tmax/Tmin-1)] + 4.5 if
%                 Tyour < Tmax, else Score = 4.5. Max 100.
%
%   out = points_acceleration(res, bench)
%
%   res   : output of lap_sim.m for tracks_fsae().accel
%   bench : OPTIONAL struct of competition benchmark values this
%           simulation cannot supply on its own:
%       bench.Tmin : lowest Corrected Time recorded by ANY team at the
%                    event (D.9.4.1) -- supply a real number once you
%                    have one, or an assumed/target value for design-
%                    stage what-if study (e.g. "if the field's best stays
%                    around last year's ~4.0 s, where do we land?")
%       bench.DOO  : OPTIONAL, your own assumed cone penalty count for
%                    this run (default 0, a clean run)
%
%   out.T_raw, out.DOO, out.T_corrected : always populated
%   out.Tmax, out.Score : populated only if bench.Tmin is supplied
%   out.note : explains why Score is [] when bench is incomplete

if nargin < 2, bench = []; end
out = struct();
out.T_raw = res.lap_time;
if isfield(bench, 'DOO') && ~isempty(bench.DOO)
    out.DOO = bench.DOO;
else
    out.DOO = 0;
end
out.T_corrected = out.T_raw + out.DOO*2; % D.9.4.1

if isempty(bench) || ~isfield(bench, 'Tmin') || isempty(bench.Tmin)
    out.Tmax = [];
    out.Score = [];
    out.note = 'Supply bench.Tmin (best Corrected Time at the event, D.9.4.1) to compute a Score.';
    return
end

% Tmin is the lowest Corrected Time of ANY team -- including this one -- so
% a simulated time that beats bench.Tmin becomes Tmin itself and scores
% the event maximum (2026-09-24, review R1-L2: it used to score >100%).
out.Tmin = min(bench.Tmin, out.T_corrected); % D.9.4.1
out.Tmax = 1.50 * out.Tmin; % D.9.4.1
out.Score = time_score_linear(out.T_corrected, out.Tmin, out.Tmax, 95.5, 4.5); % D.9.4.2/3

end
