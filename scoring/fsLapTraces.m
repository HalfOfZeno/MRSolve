function L = fsLapTraces(car, ctx, S)
%FSLAPTRACES The scorer's QSS laps WITH their telemetry (s, V, t, rpm, gear, throttle) - a read-only helper for data
% exports (16 Nov 2026: the intake / exhaust chat's rev B request D3, the full-throttle rpm histogram).
% The same steps as fsScoreCar 'qss' (scoring conventions -> bars -> grip calibration -> fsEventTimesQSS), but the bars
% and the grip calibration come from a finished fsScoreCar result S, so only the laps re-run (no bar search).
%   L = fsLapTraces(car, ctx, S)      S = fsScoreCar(car, ctx, 'qss')
%   L.autocross / L.endurance  1 x n cells of lap_sim results (ctx.tracks order); L.veh, L.ggv; L.check: the lap
%   times against S.timesRaw (must match: same car, same context)
c = fsApplyScoringConventions(car, ctx.scoringCar);
c.setup.arbFront_NmPerDeg = S.bars(1); c.setup.arbRear_NmPerDeg = S.bars(2);
c.sim.ayScale = S.ayScale;
[~, ev] = fsEventTimesQSS(c, ctx.tracks);
ax = cell(1, numel(ctx.tracks.autocross));
for k = 1:numel(ax), ax{k} = lap_sim(ctx.tracks.autocross{k}, ev.veh, ev.ggv, 1); end
L = struct('autocross', {ax}, 'endurance', {ev.enduranceLaps}, 'veh', ev.veh, 'ggv', ev.ggv);
L.check = struct('autocross_s', [cellfun(@(r) r.lap_time, ax); S.timesRaw.autocross_s(:)'], ...
    'endurance_s', [cellfun(@(r) r.lap_time, ev.enduranceLaps); S.timesRaw.endurance_s(:)']);
end
