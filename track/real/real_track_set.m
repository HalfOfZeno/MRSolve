function [tracks, w, T] = real_track_set(libRoot, event, tiers)
%REAL_TRACK_SET The real courses of the MRSolve track library for one
% event, with their weights inside the real-course pool (index.csv,
% REPORT.md section 4), ready to join trackEnsemble's generated courses.
%
%   [tracks, w] = real_track_set('C:\...\tracks', 'endurance')          % tier A
%   [tracks, w] = real_track_set(root, 'autocross', {'A','B'})
%
% event: 'endurance' | 'autocross'. A course with use_as = 'both' (FSG 2023)
% is returned as a closed flying lap for endurance and as an open
% standing-start run for autocross. w sums to 1.
% Scoring suggestion (REPORT.md): score = 0.5 * sum(w .* score_real) +
% 0.5 * mean(score_generated) until the generator is recalibrated.
if nargin < 3 || isempty(tiers), tiers = {'A'}; end
T = readtable(fullfile(libRoot, 'index.csv'), 'TextType', 'string', 'Delimiter', ',');
keep = ismember(T.ensemble_tier, string(tiers)) & (T.use_as == event | T.use_as == "both");
T = T(keep, :);
tracks = cell(1, height(T));
for k = 1:height(T)
    tracks{k} = load_real_track(fullfile(libRoot, T.csv(k)), struct('asAutocross', strcmp(event, 'autocross')));
end
w = T.weight_in_real_pool(:)' / sum(T.weight_in_real_pool);
end
