function s = score_str(score, max_score)
%SCORE_STR Small formatting helper for main_FSAE_LTS.m's points-scoring
% printout (added 2026-09-23, gap 1 of the 5-item completeness menu):
% renders " -> NN.N/MAX pts" when a Score is available, or a short note
% when it's [] (no competition bench data supplied yet).
%
%   s = score_str(score, max_score)

if isempty(score)
    s = ' -> Score n/a (no bench.Tmin supplied)';
else
    s = sprintf(' -> %.1f/%d pts', score, max_score);
end

end
