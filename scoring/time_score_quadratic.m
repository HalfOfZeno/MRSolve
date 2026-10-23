function score = time_score_quadratic(T_corrected, Tmin, Tmax, score_range, score_floor)
%TIME_SCORE_QUADRATIC Skidpad's FSAE scoring formula (D.10.4.2/3) -- same
% shape as time_score_linear.m but with the time ratio SQUARED, per the
% verified rule text (2026-09-23, FSAE Rules 2027 V1.0 p.139).
%
%   score = time_score_quadratic(T_corrected, Tmin, Tmax, score_range, score_floor)
%   (arguments identical in meaning to time_score_linear.m)
%
%   if T_corrected < Tmax:  score = score_range*[(Tmax/T)^2-1]/[(Tmax/Tmin)^2-1] + score_floor
%   else:                   score = score_floor

if T_corrected < Tmax
    score = score_range * (((Tmax/T_corrected)^2 - 1) / ((Tmax/Tmin)^2 - 1)) + score_floor;
else
    score = score_floor;
end
% clamp to [floor, floor + range]; see time_score_linear.m
score = min(max(score, score_floor), score_floor + score_range);

end
