function eff = efficiency_model(res, veh, n_laps, bench)
%EFFICIENCY_MODEL Fuel/CO2 consumption and the FSAE Efficiency Event
% scoring terms (rule D.13), driven off one simulated Endurance lap.
%
%   eff = efficiency_model(res, veh, n_laps, bench)
%
%   res     : output of lap_sim.m for ONE lap of the Endurance track
%   veh     : struct from build_vehicle.m (uses veh.engine.BSFC_g_per_kWh,
%             fuel density, CO2 factor per rule D.13.4.1, mass, aero,
%             rolling resistance and rotating inertia)
%   n_laps  : number of Endurance laps this team plans to run (so total
%             distance ~= n_laps * lap length, target ~22 km, D.12.2.1)
%   bench   : OPTIONAL struct of competition benchmark values you don't
%             control (another team's numbers) needed to get the final
%             0-100 Efficiency Score (D.13.4.6). If omitted, everything
%             that CAN be computed from your own simulation alone is
%             still returned (fuel used, CO2, your Efficiency Factor,
%             and the rule's own zero-points floor D.13.4.5), and
%             eff.Score is left empty.
%       bench.Tmin              : the fastest eligible team's TOTAL Endurance time
%                                 [s] (D.13.4.3: "the lowest Endurance time of
%                                 the fastest team which is eligible") -- NOT a
%                                 lap time; it is divided by LapTotal_Tmin
%       bench.LapTotal_Tmin     : laps completed by that team
%       (CORRECTED 2026-09-24, independent review R2-L2: this said "avg lap
%       time", which made every car look ineligible by a factor ~22)
%       bench.CO2min            : smallest CO2 mass [kg] by any eligible team
%       bench.LapTotal_CO2min   : laps completed by that team
%       bench.EfficiencyFactor_max : best (highest) Efficiency Factor at the
%                                     event (needed for D.13.4.6's denominator)
%
% Physics (REWRITTEN 2026-09-24, solver code review finding L8): an
% ENERGY BALANCE over each track segment. The crank must supply the
% tractive work the lap actually does,
%   F_tract = m_eff*ax + F_drag(V) + F_rr,   F_rr = Crr*(m*g + downforce)
%   E_crank = sum( max(F_tract, 0) * ds ) / eta_driveline
% where m_eff = m + 4*I_wheel/r^2 + eta*I_crank*(G_gear/r)^2 (the same
% rotating-inertia model as sim/solve_ax_limits.m). Fuel mass = BSFC *
% E_crank, then litres (fuel density) and CO2 via rule D.13.4.1. The old
% model, P = throttle proxy * full-load torque * omega, charged full power
% whenever the car was traction-limited and ZERO at constant speed, even
% though drag still has to be paid there (-9% fuel on the default lap).
% Not modelled: idle / overrun fuel (braking segments burn nothing), BSFC
% varying with load and rpm (constant veh.engine.BSFC_g_per_kWh), and
% the rules' "minus driver-change lap" accounting.
%
% Also reports the D.13.3 eligibility checks this simulation can evaluate:
%   eff.eligible_fuel : D.13.3.2 -- corrected fuel per lap must not exceed
%       the D.13.4.5 limit (60.06 kg CO2/100 km, "gasoline 26 ltr/100km")
%   eff.eligible_time : D.13.3.1 -- average lap time <= 1.45 x the fastest
%       team's average lap (needs bench.Tmin/bench.LapTotal_Tmin, else [])

ep = veh.engine;
if nargin < 4, bench = []; end

% --- energy balance per segment (node i -> next node) ---
g   = 9.81;
m   = veh.mass_total;
r   = veh.wheel_radius;
eta = veh.driveline.driveline_efficiency;
Crr = getfield_or(veh, 'rolling_resistance_coeff', 0);
Iw  = getfield_or(veh, 'wheel_inertia_kgm2', 0);
Ie  = getfield_or(veh.driveline, 'crank_inertia_kgm2', 0);

N = numel(res.V);
if numel(res.dt) >= N && res.dt(N) > 0
    jn = [2:N, 1];                    % closed track: last segment wraps
else
    jn = [2:N, N];                    % open track: last node has no segment
end
ds   = res.V * 0;
seg  = res.dt > 0;
Vmid = 0.5 * (res.V + res.V(jn));
ds(seg) = Vmid(seg) .* res.dt(seg);
gear = max(res.gear, 1);
mEng = eta * Ie * (gear_total_ratio(gear, veh.driveline) / r).^2;
mEff = m + 4 * Iw / r^2 + mEng;
[Fdown, Fdrag] = aero_forces(Vmid, veh.aero, res.ax);
F_tract = mEff .* res.ax + Fdrag + Crr * (m * g + Fdown);
E_crank_J = sum(max(F_tract(seg), 0) .* ds(seg)) / eta;

fuel_kg_lap = ep.BSFC_g_per_kWh / 1000 * (E_crank_J / 3.6e6);   % g/kWh -> kg/kWh

switch lower(ep.fuel)
    case 'e85'
        rho_fuel  = getfield_or(ep, 'E85_density_kg_per_L', 0.781);  % E85 ~0.78 kg/L (not gasoline's 0.745)
        co2_per_L = ep.E85_CO2_kg_per_L;                             % D.13.4.1.b
    otherwise
        rho_fuel  = ep.gasoline_density_kg_per_L;
        co2_per_L = ep.gasoline_CO2_kg_per_L;                        % D.13.4.1.a
end
fuel_L_lap = fuel_kg_lap / rho_fuel;
CO2_kg_lap = fuel_L_lap * co2_per_L;

eff = struct();
eff.note = '';
eff.fuel_L_per_lap = fuel_L_lap;
eff.CO2_kg_per_lap = CO2_kg_lap;
eff.n_laps = n_laps;
eff.fuel_L_total = fuel_L_lap * n_laps;
eff.CO2_kg_total = CO2_kg_lap * n_laps;
eff.E_crank_kJ_per_lap = E_crank_J / 1000;
eff.T_your = res.lap_time;          % your average Endurance lap time [s]

% --- Rule D.13.4.5 zero-points floor ---
% D.13.4.5 defines the zero-score reference car as one that (a) drives at
% Tyour = 1.45*Tmin (the slowest time that still earns a non-zero
% Efficiency Score) and (b) burns fuel at a FIXED absolute CO2 rate of
% 60.06 kgCO2/100km (gasoline baseline) -- a constant, not derived from
% any team's actual CO2 numbers.
%
% Re-deriving EfficiencyFactor_min from D.13.4.4's ratio structure:
%   EF = (Tmin/LapTotal_Tmin)/(Tyour/Lapyours) * (CO2min/LapTotal_CO2min)/(CO2your/Lapyours)
% At the floor, comparing over the same lap count, the TIME term collapses
% to a genuine constant: Tmin/Tyour_floor = Tmin/(1.45*Tmin) = 1/1.45,
% independent of competition data. The CO2 term does NOT collapse the
% same way: it is (this event's real CO2min-per-lap) / (this floor car's
% FIXED CO2-per-lap), and the numerator is real competition data -- so
% EfficiencyFactor_min is only ever exactly 1 if bench.CO2min per lap
% happens to equal the fixed floor rate, which is a coincidence, not a
% mathematical identity. (A previous version of this file computed a
% self-cancelling x/x * y/y expression that always equals 1 regardless of
% the actual numbers, then discarded it in favor of a hardcoded 1 -- that
% was dead, misleading code masking this exact error.)
CO2_per_100km_floor = 60.06; % kgCO2/100km, gasoline baseline, D.13.4.5
if isfield(res, 'length') && ~isempty(res.length)
    lap_km = res.length / 1000;          % full lap incl. the wrap segment
else
    lap_km = sum(ds) / 1000;
end
eff.lap_km = lap_km;
eff.CO2_kg_per_100km = CO2_kg_lap / lap_km * 100;
eff.fuel_L_per_100km = fuel_L_lap / lap_km * 100;
eff.eligible_fuel = eff.CO2_kg_per_100km <= CO2_per_100km_floor;   % D.13.3.2
eff.eligible_time = [];
if ~isempty(bench) && isfield(bench, 'Tmin') && isfield(bench, 'LapTotal_Tmin') && ~isempty(bench.Tmin) && ~isempty(bench.LapTotal_Tmin)
    lapTmin = bench.Tmin / bench.LapTotal_Tmin;
    if lapTmin < 0.3 * eff.T_your
        warning('efficiency_model:benchTmin', ['bench.Tmin / bench.LapTotal_Tmin = %.2f s per lap, far below this car''s %.1f s ', ...
            '-- bench.Tmin must be the fastest team''s TOTAL Endurance time, not a lap time.'], lapTmin, eff.T_your);
    end
    eff.eligible_time = eff.T_your <= 1.45 * lapTmin;   % D.13.3.1
end
CO2_your_floor_per_lap = CO2_per_100km_floor/100 * lap_km; % [kg], THIS car's lap length
time_ratio_min = 1/1.45; % Tmin/Tyour_floor, a true constant per D.13.4.5

if ~isempty(bench) && isfield(bench, 'CO2min') && isfield(bench, 'LapTotal_CO2min') ...
        && ~isempty(bench.CO2min) && ~isempty(bench.LapTotal_CO2min) && bench.LapTotal_CO2min > 0
    per_lap_co2_min = bench.CO2min / bench.LapTotal_CO2min;
    EfficiencyFactor_min = time_ratio_min * (per_lap_co2_min / CO2_your_floor_per_lap);
else
    % Cannot compute the real floor without the event's actual best CO2
    % number -- report as unavailable (NaN) rather than silently
    % assuming 1, which would bias eff.Score whenever it IS computed below.
    EfficiencyFactor_min = NaN;
end
eff.EfficiencyFactor_min = EfficiencyFactor_min;

% --- Your own Efficiency Factor, D.13.4.4 ---
% EfficiencyFactor = (Tmin/LapTotal_Tmin)/(Tyour/Lapyours) * (CO2min/LapTotal_CO2min)/(CO2your/Lapyours)
haveBench = ~isempty(bench) && all(isfield(bench, {'Tmin', 'LapTotal_Tmin', 'CO2min', 'LapTotal_CO2min'}));
if ~haveBench
    % No (or incomplete) competition data yet: report the SELF-REFERENCED factor (i.e.
    % "how would I score if I were also the benchmark-setter"), which is
    % always 1 -- useful only as a sanity check that the formula wiring
    % is correct. Populate `bench` once you have real competition numbers.
    eff.EfficiencyFactor_your = 1;
    eff.Score = [];
    eff.note = ['Supply the `bench` struct (competition Tmin/LapTotal_Tmin/CO2min/', ...
        'LapTotal_CO2min/EfficiencyFactor_max) to compute a real 0-100 Efficiency Score, D.13.4.6.'];
else
    per_lap_time_min = bench.Tmin / bench.LapTotal_Tmin;
    per_lap_time_your = eff.T_your / 1; % eff.T_your is already per-lap
    per_lap_co2_min = bench.CO2min / bench.LapTotal_CO2min;
    per_lap_co2_your = eff.CO2_kg_per_lap / 1;

    eff.EfficiencyFactor_your = (per_lap_time_min/per_lap_time_your) * (per_lap_co2_min/per_lap_co2_your);

    if isfield(bench, 'EfficiencyFactor_max') && ~isempty(bench.EfficiencyFactor_max) && ~isnan(EfficiencyFactor_min)
        eff.Score = 100 * (eff.EfficiencyFactor_your - EfficiencyFactor_min) / ...
                          (bench.EfficiencyFactor_max - EfficiencyFactor_min);
        eff.Score = min(max(eff.Score, 0), 100);                 % D.13.4.6 range
        if ~eff.eligible_fuel || isequal(eff.eligible_time, false)
            eff.Score = 0;                                       % D.13.3.1 / D.13.3.2: zero points
            eff.note = 'Not eligible for Efficiency points (D.13.3.1 time or D.13.3.2 fuel limit): Score = 0.';
        end
    else
        eff.Score = [];
        eff.note = ['Supply bench.EfficiencyFactor_max AND bench.CO2min/', ...
            'bench.LapTotal_CO2min to compute the final D.13.4.6 Score ', ...
            '(EfficiencyFactor_min needs the event''s real CO2min too).'];
    end
end

end
