function score = time_score_linear(T_corrected, Tmin, Tmax, score_range, score_floor)
%TIME_SCORE_LINEAR Shared FSAE dynamic-event scoring formula used by
% Acceleration (D.9.4.2/3), Autocross (D.11.4.2/3), and Endurance's time
% component (D.12.13.2, with score_floor=0). Verified 2026-09-23 by
% direct visual read of FSAE Rules 2027 V1.0, pp.136-147
% (Google Drive: FSAE -> 01 Rules & Compliance) -- see time_score_quadratic.m for
% Skidpad's different, SQUARED version (D.10.4.2).
%
%   score = time_score_linear(T_corrected, Tmin, Tmax, score_range, score_floor)
%
%   T_corrected : this team's Corrected Time [s] (already includes any
%                 cone/off-course penalties -- see the per-event caller)
%   Tmin        : lowest Corrected Time recorded by ANY team at the event
%                 (a real competition benchmark this codebase cannot
%                 supply on its own -- see the per-event wrapper's `bench`
%                 argument)
%   Tmax        : this event's zero-credit time threshold, ALREADY the
%                 event-specific percentage of Tmin (150% Accel, 145%
%                 Autocross/Endurance) -- computed by the caller, not here
%   score_range : the formula's leading coefficient (95.5 Accel, 118.5
%                 Autocross, 250 Endurance time)
%   score_floor : the additive constant / floor score when T_corrected >=
%                 Tmax (4.5 Accel, 6.5 Autocross, 0 Endurance -- Endurance
%                 has NO floor: a non-finish scores zero, not a consolation
%                 minimum, since D.12.13.2.b gives no "> Tmax" floor term the
%                 way D.9/D.11 do)
%
% Formula (identical shape across all three rules, only the constants
% differ):
%   if T_corrected < Tmax:  score = score_range*[(Tmax/T-1)/(Tmax/Tmin-1)] + score_floor
%   else:                   score = score_floor

if T_corrected < Tmax
    score = score_range * ((Tmax/T_corrected - 1) / (Tmax/Tmin - 1)) + score_floor;
else
    score = score_floor;
end
% clamp to the rule's range [floor, floor + range]: Tmin <= T_corrected by
% definition (callers pass min(bench.Tmin, T)), this only guards bad inputs
score = min(max(score, score_floor), score_floor + score_range);

end
