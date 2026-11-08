function [T, ev] = fsEventTimesQSS(car, tracks)
%FSEVENTTIMESQSS QSS event times of a ready-to-score car (bars and car.sim.ayScale already set) on the scoring context's
% courses. Reproduces the TIME part of opt/private/robustPoints.m (ensemble branch) operation for operation, without its
% FSAE points, its rule check and its try/catch (an error here propagates to the caller).
%
%   [T, ev] = fsEventTimesQSS(car, tracks)
%   car     car struct (setup final; car.derived is dropped and re-derived at level 'standard')
%   tracks  ctx.tracks: .autocross and .endurance, each a 1 x n cell of lap_sim track structs (n >= 1)
%   T       1 x 4 s: [Acceleration run, Skidpad run (one timed circle), mean Autocross lap over tracks.autocross,
%           mean Endurance LAP over tracks.endurance]. Acceleration / Skidpad use the rule geometry of
%           track/tracks_fsae.m sized for this car, lap_sim with car.sim.n_loops; ensemble courses use n_loops = 1
%           (exactly as robustPoints / runEvent do).
%   ev      .veh, .ggv (the vehicle and envelope the laps ran on), .enduranceLaps (1 x n cell of lap_sim results, for
%           the fuel model), .autocrossLap_s / .enduranceLap_s (1 x n per-course lap times, s)
if ~isstruct(tracks) || ~isfield(tracks, 'autocross') || ~isfield(tracks, 'endurance') ...
        || ~iscell(tracks.autocross) || ~iscell(tracks.endurance) || isempty(tracks.autocross) || isempty(tracks.endurance)
    error('fsScoreCar:tracks', 'ctx.tracks must hold non-empty cells .autocross and .endurance (the course ensemble).');
end
% --- robustPoints lines 33-37 ---
car = carRederiveTotals(car); car.model = 'qss';
if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
car = carDerive(car, 'standard');
veh = build_vehicle(car); ggv = build_ggv(veh, car.sim.V_grid_mps);
% --- robustPoints lines 43-46 via runEvent (qss, veh/ggv given, rule track, no racing line on these two events) ---
ft = tracks_fsae(car.sim.mesh_m, veh);
rA = lap_sim(ft.accel, veh, ggv, car.sim.n_loops);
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
