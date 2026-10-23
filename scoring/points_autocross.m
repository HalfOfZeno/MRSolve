function out = points_autocross(res, bench)
%POINTS_AUTOCROSS FSAE Autocross Event (D.11) points score.
%
% res: lap_sim.m output for tracks_fsae().autocross_example -- an
% ILLUSTRATIVE layout built to satisfy the D.11.1.1 envelope constraints
% (no official fixed Autocross layout is published; swap in the real
% event layout once it's known for an accurate T_raw -- see
% track/tracks_fsae.m's header).
%
% Rule citations (D.9-D.13 formulas verified 2026-09-23 by direct visual
% read of FSAE Rules 2027 V1.0 pp.136-147, Google Drive: FSAE -> 01 Rules & Compliance):
%   D.11.3.1 : DOO (cones) = 2 s penalty each
%   D.11.3.2 : OC (off course) = 20 s penalty ADDED (unlike Accel/Skidpad,
%              an Autocross OC is NOT an automatic DNF)
%   D.11.4.1 : Corrected Time = Run Time + (DOO*2) + (OC*20); Tmax = 145%*Tmin
%   D.11.4.2/3 : Score = 118.5*[(Tmax/Tyour-1)/(Tmax/Tmin-1)] + 6.5 if
%                Tyour < Tmax, else Score = 6.5. Max 125.
%
%   out = points_autocross(res, bench)
%   res   : output of lap_sim.m for tracks_fsae().autocross_example
%   bench : OPTIONAL, bench.Tmin (D.11.4.1, real competition benchmark
%           this simulation cannot supply on its own), bench.DOO (default
%           0), bench.OC (default 0)

if nargin < 2, bench = []; end
out = struct();
out.T_raw = res.lap_time;
if isfield(bench, 'DOO') && ~isempty(bench.DOO)
    out.DOO = bench.DOO;
else
    out.DOO = 0;
end
if isfield(bench, 'OC') && ~isempty(bench.OC)
    out.OC = bench.OC;
else
    out.OC = 0;
end
out.T_corrected = out.T_raw + out.DOO*2 + out.OC*20; % D.11.4.1

if isempty(bench) || ~isfield(bench, 'Tmin') || isempty(bench.Tmin)
    out.Tmax = [];
    out.Score = [];
    out.note = 'Supply bench.Tmin (best Corrected Time at the event, D.11.4.1) to compute a Score.';
    return
end

% Tmin is the lowest Corrected Time of ANY team -- including this one -- so
% a simulated time that beats bench.Tmin becomes Tmin itself and scores
% the event maximum (2026-09-24, review R1-L2: it used to score >100%).
out.Tmin = min(bench.Tmin, out.T_corrected); % D.11.4.1
out.Tmax = 1.45 * out.Tmin; % D.11.4.1
out.Score = time_score_linear(out.T_corrected, out.Tmin, out.Tmax, 118.5, 6.5); % D.11.4.2/3

end
