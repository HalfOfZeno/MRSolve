function total = fsae_total_score(scores)
%FSAE_TOTAL_SCORE Sum the 5 FSAE Dynamic Event point scores (D.9-D.13)
% into the overall dynamic-event point total -- 675 points max
% (100 Accel + 75 Skidpad + 125 Autocross + 275 Endurance + 100
% Efficiency). Static/design events (out of scope for this lap-time tool)
% are NOT included.
%
%   total = fsae_total_score(scores)
%   scores : struct with fields .accel, .skidpad, .autocross, .endurance,
%            .efficiency -- each either a numeric Score (0-100/75/125/
%            275/100) or [] (unavailable, e.g. no bench data supplied yet)
%
%   total.sum          : sum of whichever scores ARE available
%   total.max_possible : 675 (always; the true event-budget ceiling)
%   total.missing      : cell array of field names that were [] and so
%                         excluded from total.sum -- check this before
%                         treating total.sum as a real overall score; a
%                         partial sum with missing events is NOT the same
%                         as "how many points this car would actually
%                         score," since a missing event's true value could
%                         be anywhere from its floor to its max.

fields = {'accel', 'skidpad', 'autocross', 'endurance', 'efficiency'};
maxes  = [100, 75, 125, 275, 100];

total = struct();
total.sum = 0;
total.max_possible = sum(maxes);
total.missing = {};

for i = 1:numel(fields)
    f = fields{i};
    if isfield(scores, f) && ~isempty(scores.(f))
        total.sum = total.sum + scores.(f);
    else
        total.missing{end+1} = f;
    end
end

end
