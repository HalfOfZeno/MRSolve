function [T, ev] = fsEventTimesQSS(car, tracks)
%FSEVENTTIMESQSS QSS event times of a ready-to-score car (bars and car.sim.ayScale already set) on the scoring context's
% courses. Reproduces the TIME part of opt/private/robustPoints.m (ensemble branch) operation for operation, without its
% FSAE points, its rule check and its try/catch (an error here propagates to the caller).
%
%   [T, ev] = fsEventTimesQSS(car, tracks)
%   car     car struct (setup final; car.derived is dropped and re-derived at level 'standard' by fsQssVehicle)
%   tracks  ctx.tracks: .autocross and .endurance, each a 1 x n cell of lap_sim track structs (n >= 1)
%   T       1 x 4 s: [Acceleration run, Skidpad run (one timed circle), mean Autocross lap over tracks.autocross,
%           mean Endurance LAP over tracks.endurance]. Acceleration / Skidpad use the rule geometry of
%           track/tracks_fsae.m sized for this car, lap_sim with car.sim.n_loops; the courses use n_loops = 1
%           (exactly as robustPoints / runEvent do).
%   ev      .veh, .ggv (the vehicle and envelope the laps ran on), .enduranceLaps (1 x n cell of lap_sim results, for
%           the fuel model), .autocrossLap_s / .enduranceLap_s (1 x n per-course lap times, s, ctx.tracks order)
if ~isstruct(tracks) || ~isfield(tracks, 'autocross') || ~isfield(tracks, 'endurance') ...
        || ~iscell(tracks.autocross) || ~iscell(tracks.endurance) || isempty(tracks.autocross) || isempty(tracks.endurance)
    error('fsScoreCar:tracks', 'ctx.tracks must hold non-empty cells .autocross and .endurance (the scoring courses).');
end
% --- robustPoints lines 33-37 ---
car0 = car;
[veh, ggv, car] = fsQssVehicle(car);
% --- robustPoints lines 43-46 via runEvent (qss, veh/ggv given, rule track, no racing line on these two events) ---
ft = tracks_fsae(car.sim.mesh_m, veh);
rA = lap_sim(ft.accel, veh, ggv, car.sim.n_loops);
% --- launch floor = model B (lead decision 22 Nov 2026; MR003A_PERF_001, job e147) ---
% Acceleration keeps the clutch-slip launch at launch_rpm (a real standing start). The rolling events run with the clutch
% engaged: launch_rpm = min_usable_rpm + 1, so below the 1st-gear sync speed the engine runs at its natural rpm instead of
% being held at peak torque by slip in every slow corner. car.sim.launchFloorAllEvents = true restores the old model A.
if ~(isfield(car0, 'sim') && isfield(car0.sim, 'launchFloorAllEvents') && car0.sim.launchFloorAllEvents)
    cB = car0; cB.powertrain.engine.launch_rpm_auto = false; cB.powertrain.engine.launch_rpm = veh.engine.min_usable_rpm + 1;
    [veh, ggv] = fsQssVehicle(cB);
end
rS = lap_sim(ft.skidpad, veh, ggv, car.sim.n_loops);
% --- robustPoints meanLap (lines 49 / 55, 68-72) ---
[tAX, ~] = meanLap(tracks.autocross, veh, ggv);
[tEN, rEN] = meanLap(tracks.endurance, veh, ggv);
T = [rA.lap_time, rS.lap_time, mean(tAX), mean(tEN)];
ev = struct('veh', veh, 'ggv', ggv, 'enduranceLaps', {rEN}, 'autocrossLap_s', tAX, 'enduranceLap_s', tEN);
end

function [tt, rr] = meanLap(trs, veh, ggv)
tt = zeros(1, numel(trs)); rr = cell(1, numel(trs));
for k = 1:numel(trs), rr{k} = lap_sim(trs{k}, veh, ggv, 1); tt(k) = rr{k}.lap_time; end
end
