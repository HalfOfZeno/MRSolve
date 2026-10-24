function [pts, info] = robustPoints(car, ctx)
%ROBUSTPOINTS The whole-car optimizer's ONE objective (24 Oct 2026): the
% dynamic-event points of a car scored against ctx.bench (pointsContext.m),
% with Autocross / Endurance as the MEAN over the rule-course ensemble when
% ctx.tracks is set, else on the suite's fixed example layouts.
%
%   [pts, info] = robustPoints(car, ctx)
%   pts         points (Acceleration D.9.4 + Skidpad D.10.4 + Autocross
%               D.11.4 + Endurance D.12.13 time score). The rule formulas are
%               used UNCLAMPED on purpose: a car that beats the benchmark
%               keeps showing its gain to the optimizer (the rule caps at
%               Tmin; R.before / R.after use the capped runAllEvents score).
%               Efficiency points are not in the stage objective. NaN when
%               the car does not run (info.error).
%   info.times  [accel skidpad autocross endurance] (ensemble events: the
%               mean lap over the courses), info.perEvent (points), info.rules
%               (checkRules on this car), info.veh / info.ggv
info = struct('error', '');
pts = NaN;
try
    car = carRederiveTotals(car); car.model = 'qss';
    if isfield(car, 'derived'), car = rmfield(car, 'derived'); end
    car = carDerive(car, 'standard');
    veh = build_vehicle(car); ggv = build_ggv(veh, car.sim.V_grid_mps);
    info.veh = veh; info.ggv = ggv;
    info.rules = checkRules(car, struct('veh', veh));
    eo = struct('veh', veh, 'ggv', ggv, 'progress', @(f, m) []);
    b = ctx.bench;
    T = nan(1, 4); P = nan(1, 4);
    % Acceleration and Skidpad are rule-defined geometries: always the suite's own
    r = runEvent(car, 'Acceleration', eo); T(1) = r.res.lap_time;
    P(1) = linearScore(T(1), b.accel.Tmin, 1.5, 95.5, 4.5);                      % D.9.4
    r = runEvent(car, 'Skidpad', eo); T(2) = r.res.lap_time;
    P(2) = quadraticScore(T(2), b.skidpad.Tmin, 1.25, 71.5, 3.5);                % D.10.4
    ens = ctx.tracks;
    if isstruct(ens) && isfield(ens, 'autocross') && ~isempty(ens.autocross)
        T(3) = meanLap(ens.autocross, veh, ggv); Tmin = ctx.TminEns.autocross;
    else
        r = runEvent(car, 'Autocross', eo); T(3) = r.res.lap_time; Tmin = b.autocross.Tmin;
    end
    P(3) = linearScore(T(3), Tmin, 1.45, 118.5, 6.5);                            % D.11.4
    if isstruct(ens) && isfield(ens, 'endurance') && ~isempty(ens.endurance)
        T(4) = meanLap(ens.endurance, veh, ggv); Tmin = ctx.TminEns.endurance;
        P(4) = linearScore(T(4), Tmin, 1.45, 250, 0);                            % D.12.13 on the mean lap
    else
        r = runEvent(car, 'Endurance', eo); T(4) = r.res.lap_time;
        P(4) = linearScore(r.total_time_s, b.endurance.Tmin, 1.45, 250, 0);      % D.12.13 on the run time
    end
    info.times = T; info.perEvent = P;
    pts = sum(P);
catch ME
    info.error = ME.message;
end
end

function t = meanLap(trs, veh, ggv)
tt = zeros(1, numel(trs));
for k = 1:numel(trs), rr = lap_sim(trs{k}, veh, ggv, 1); tt(k) = rr.lap_time; end
t = mean(tt);
end

function s = linearScore(T, Tmin, kmax, range, floorScore)
% D.9.4 / D.11.4 / D.12.13 shape, unclamped above the rule's cap (see header)
Tmax = kmax * Tmin;
s = range * ((Tmax / T - 1) / (Tmax / Tmin - 1)) + floorScore;
s = max(s, floorScore);
end

function s = quadraticScore(T, Tmin, kmax, range, floorScore)
% D.10.4 shape (squared), unclamped above the cap
Tmax = kmax * Tmin;
s = range * (((Tmax / T)^2 - 1) / ((Tmax / Tmin)^2 - 1)) + floorScore;
s = max(s, floorScore);
end
