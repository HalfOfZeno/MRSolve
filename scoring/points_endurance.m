function out = points_endurance(res, n_laps_completed, n_laps_total, bench)
%POINTS_ENDURANCE FSAE Endurance Event (D.12) points score -- Time Score
% (verified formula) + Laps Score (up to 25 pts, exact interpolation NOT
% given in the rules text -- see the flagged ASSUMPTION below).
%
% Rule citations (FSAE Rules 2027 V1.0 pp.141-145, Google Drive: FSAE ->
% 01 Rules & Compliance; numbering CORRECTED 2026-09-24 from D.12.5.x,
% which in V1.0 is the Endurance Event Procedure, to D.12.13.x):
%   D.12.13.1 : Endurance Run Time = total time for the two drivers, minus
%               the driver-change lap and any mechanical-black-flag time,
%               plus D.14.2 penalty time. Corrected Time = Endurance Run
%               Time + (DOO*2) + (OC*20) -- penalties are added to the
%               TOTAL, and Tmin/Tmax (= 145% of Tmin) are TOTAL corrected
%               times. Here Run Time = n_laps_completed * res.lap_time
%               (identical representative laps; driver change / black-flag
%               time not modelled). FIX 2026-09-24 (solver code review): the
%               previous version added DOO/OC penalties to a single lap time
%               and compared that against Tmin, which overweights every cone
%               by the lap count.
%   D.12.13.2 : Time Score = 250*[(Tmax/Tyour-1)/(Tmax/Tmin-1)] if
%               Tyour < Tmax, ELSE 0 -- note NO additive floor constant,
%               unlike D.9/D.11 (a non-finishing car scores zero Time
%               Score, not a consolation minimum: the car must actually
%               complete the event to earn Endurance time points at all)
%   D.12.13.3/4 : Laps Score max 25 points; Endurance Score = Time Score +
%               Laps Score. Max 275 (250 time + 25 laps).
%
% ASSUMPTION FLAGGED: the rules text caps Endurance Laps Score at 25
% points "based on the laps and/or parts of Endurance completed," but
% does NOT give an explicit interpolation formula anywhere in pp.141-145
% (unlike every other number used in this file, which is quoted verbatim
% from the verified PDF). This function assumes the most natural
% reading -- LINEAR proportional credit for the fraction of total laps
% completed:
%   Laps Score = 25 * min(n_laps_completed / n_laps_total, 1)
% Treat out.LapsScore as an ENGINEERING ESTIMATE, not a verified rule
% number, until the official scoring spreadsheet or judge guidance is
% checked against it (out.LapsScore_is_assumption is set true as a
% machine-readable flag for exactly this reason).
%
%   out = points_endurance(res, n_laps_completed, n_laps_total, bench)
%
%   res               : lap_sim.m output for ONE representative Endurance lap
%   n_laps_completed  : laps this car is assumed/simulated to complete
%                       (pass n_laps_total for a full, no-DNF run)
%   n_laps_total      : the full Endurance distance's lap count (see
%                       track/tracks_fsae.m's endurance_laps_for_distance)
%   bench             : OPTIONAL bench.Tmin (lowest TOTAL Endurance
%                       Corrected Time recorded by any team, D.12.13.1),
%                       bench.DOO, bench.OC (whole-run penalty counts,
%                       default 0)
%
%   out.T_lap        : representative lap time [s]
%   out.T_raw        : Endurance Run Time = n_laps_completed * T_lap [s]
%   out.T_corrected  : T_raw + DOO*2 + OC*20 [s] (D.12.13.1)

if nargin < 4, bench = []; end
out = struct();
out.T_lap = res.lap_time;
out.T_raw = n_laps_completed * out.T_lap;   % Endurance Run Time (D.12.13.1)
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
out.T_corrected = out.T_raw + out.DOO*2 + out.OC*20; % D.12.13.1 (penalties on the TOTAL)

out.n_laps_completed = n_laps_completed;
out.n_laps_total = n_laps_total;
out.LapsScore = 25 * min(n_laps_completed / max(n_laps_total, eps), 1); % ASSUMPTION, see header
out.LapsScore_is_assumption = true;

if isempty(bench) || ~isfield(bench, 'Tmin') || isempty(bench.Tmin)
    out.Tmax = [];
    out.TimeScore = [];
    out.Score = [];
    out.note = 'Supply bench.Tmin (lowest TOTAL Endurance Corrected Time at the event, D.12.13.1) to compute a Time Score.';
    return
end

% Tmin is the lowest Corrected Time of ANY team -- including this one -- so
% a simulated time that beats bench.Tmin becomes Tmin itself and scores
% the event maximum (2026-09-24, review R1-L2: it used to score >100%).
out.Tmin = min(bench.Tmin, out.T_corrected); % D.12.13.1
out.Tmax = 1.45 * out.Tmin; % D.12.13.1
out.TimeScore = time_score_linear(out.T_corrected, out.Tmin, out.Tmax, 250, 0); % D.12.13.2, no floor
out.Score = out.TimeScore + out.LapsScore;

end
