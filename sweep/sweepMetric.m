function [val, names] = sweepMetric(car, metric, eo)
%SWEEPMETRIC Evaluate a sweep / optimizer objective for one car.
%
%   [val, names] = sweepMetric(car, metric, eo)
%     metric : 'Autocross' | 'Skidpad' | 'Acceleration' | 'Endurance'
%                -> that event's time [s] (runEvent with eo)
%              'AllEvents' -> struct of the four times + endurance total
%              'Points'    -> minus the total D.9-D.13 score (a cost; needs
%                             eo.bench with .accel/.skidpad/.autocross/
%                             .endurance Tmin, else the raw times are scored
%                             against themselves = 0 information)
%              'Stability' -> struct with understeerGradient_degPerG,
%                             ayMaxTrim_g (at eo.V, default 15 m/s),
%                             stabilityMoment_NmPerDeg, plus trailOvershoot_pct
%                             / trailRearMargin and slalomMaxSpeed_mps when
%                             eo.full is true (transient model, slower)
%              function handle @(car, eo) -> scalar or struct of scalars
%     val    : scalar, or a struct of scalars
%     names  : fieldnames of val (cellstr) - {'value'} for a scalar
if nargin < 3 || isempty(eo), eo = struct(); end
eo.progress = @(f, m) [];
car = carRederiveTotals(car);                            % sums (total mass, width) follow the swept fields
car.model = getfield_or(eo, 'model', 'qss');             % sweeps run the QSS solver unless eo.model = 'transient'
if isa(metric, 'function_handle')
    val = metric(car, eo);
elseif ischar(metric) || isstring(metric)
    switch lower(char(metric))
        case {'autocross', 'skidpad', 'acceleration', 'endurance'}
            out = runEvent(car, char(metric), eo);
            val = out.res.lap_time;
        case 'allevents'
            all = runAllEvents(car, getfield_or(eo, 'bench', struct()), eo);
            val = struct('accel_s', all.accel.res.lap_time, 'skidpad_s', all.skidpad.res.lap_time, ...
                'autocross_s', all.autocross.res.lap_time, 'enduranceLap_s', all.endurance.res.lap_time, ...
                'enduranceTotal_s', all.endurance.total_time_s);
        case 'points'
            all = runAllEvents(car, getfield_or(eo, 'bench', struct()), eo);
            sc = [all.accel.pts.Score, all.skidpad.pts.Score, all.autocross.pts.Score, all.endurance.pts.Score];
            sc = sc(~isnan(sc));
            val = -sum(sc);
        case 'stability'
            V = getfield_or(eo, 'V', 15);
            veh = build_vehicle(car);
            M = transientBuildModel(car, veh); M.useMex = transientMexOk(M);
            mmd = yawMomentDiagram(car, V, struct('veh', veh, 'M', M, 'beta_deg', -10:2:10));
            val = struct('understeerGradient_degPerG', mmd.understeerGradient_degPerG, 'ayMaxTrim_g', mmd.ayMaxTrim_g, ...
                'stabilityMoment_NmPerDeg', mmd.stabilityMoment_NmPerDeg, 'stabilityAtLimit_NmPerDeg', mmd.stabilityIndexAtLimit);
            if getfield_or(eo, 'full', false)
                ggv = build_ggv(veh, car.sim.V_grid_mps);
                tb = maneuverTrailBrake(car, getfield_or(eo, 'cornerRadius', 12), struct('veh', veh, 'M', M, 'ggv', ggv));
                sl = maneuverSlalom(car, 12, getfield_or(eo, 'slalomSpacing', 9.14), struct('veh', veh, 'M', M, 'findMaxSpeed', true));
                val.trailOvershoot_pct = tb.rOvershoot_pct; val.trailRearMargin = tb.stabilityIndex;
                val.trailBetaPeak_deg = tb.betaPeak_deg; val.slalomMaxSpeed_mps = sl.maxSpeed_mps;
            end
        otherwise
            error('sweepMetric:metric', 'Unknown metric ''%s''.', char(metric));
    end
else
    error('sweepMetric:metric', 'metric must be an event name, ''AllEvents'', ''Points'', ''Stability'' or a function handle.');
end
if isstruct(val), names = fieldnames(val)'; else, names = {'value'}; end
end
