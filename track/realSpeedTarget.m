function [target, T] = realSpeedTarget(veh, ggv, libRoot, event, tiers)
%REALSPEEDTARGET This car's average-speed distribution on the REAL courses
% of the track library (8 Nov 2026): the [p10 p50 p90] km/h target for
% generateRuleTrack / trackEnsemble with calibrate = 'car'. FS 2027 has no
% average-speed envelope (FSAE D.11 / D.12's 40-48 / 48-57 km/h are not FS
% rules), so the only defensible speed target is the one the real courses
% give THIS car.
%
%   target = realSpeedTarget(veh, ggv, libRoot, 'endurance')        % tier A
%   [target, T] = realSpeedTarget(veh, ggv, libRoot, 'autocross', {'A', 'B'})
%     libRoot  the library's data/tracks folder (index.csv)
%     tiers    default {'A'}; centreline variants only
%   target   [p10 p50 p90] km/h (numpy-linear percentiles, unweighted)
%   T        table: slug, length_m, lapTime_s, avgSpeed_kmh, weight
% Needs track/real/real_track_set.m + load_real_track.m (the library loaders).
% Autocross courses are run open from a standing start (the loop is opened
% at s = 0; the 0.30 m staging piece is not timed), endurance closed (flying).
if nargin < 5 || isempty(tiers), tiers = {'A'}; end
event = validatestring(event, {'autocross', 'endurance'});
[tracks, w, I] = real_track_set(libRoot, event, tiers);
keep = I.variant == "centreline";
tracks = tracks(keep); w = w(keep); I = I(keep, :);
n = numel(tracks); v = zeros(n, 1); lt = zeros(n, 1); L = zeros(n, 1);
for k = 1:n
    t = tracks{k};
    res = lap_sim(t, veh, ggv, 1 + 2 * t.closed);
    L(k) = t.length - getfield_or(t, 'timing_start_s', 0);
    lt(k) = res.lap_time; v(k) = 3.6 * L(k) / res.lap_time;
end
target = [pctl(v, 10), pctl(v, 50), pctl(v, 90)];
T = table(cellstr(I.slug), L, lt, v, w(:), 'VariableNames', {'slug', 'length_m', 'lapTime_s', 'avgSpeed_kmh', 'weight'});
end

function p = pctl(x, q)
x = sort(x(~isnan(x)));
if isempty(x), p = NaN; return, end
pos = (numel(x) - 1) * q / 100; lo = floor(pos); f = pos - lo;
p = x(lo + 1);
if lo + 2 <= numel(x), p = p + f * (x(lo + 2) - x(lo + 1)); end
end
