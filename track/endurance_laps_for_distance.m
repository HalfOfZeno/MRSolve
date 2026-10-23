function n_laps = endurance_laps_for_distance(lap_length_m, target_total_m)
%ENDURANCE_LAPS_FOR_DISTANCE Number of laps of a given base lap needed to
% reach (at least) the target Endurance distance (~22 km, rule D.12.2.1).
if nargin < 2 || isempty(target_total_m), target_total_m = 22000; end
n_laps = ceil(target_total_m / lap_length_m);
end
