function F = fuelModelSI(res, veh, opts)
%FUELMODELSI Fuel used on one simulated lap by the restricted CBR600RR, from the SUITE'S OWN ENGINE MODEL (3 Nov 2026).
% Replaces the constant-BSFC energy balance of efficiency_model.m with load- and rpm-dependent fuel flow, built from the
% same parameters that already shape the restricted torque curve (powertrain/engine/engine_params_default.m):
%   brake power   P_b  = (m_eff ax + F_drag + F_rr) V / eta_driveline          (segment energy balance, as efficiency_model)
%   friction      P_f  = fmep(S_p) Vd/(4 pi) w,  fmep = 0.40 + 0.06 S_p bar    (engine_friction_torque)
%   pumping       P_p  = (1 - L_i) p0 Vd/(4 pi) w                              (part throttle: MAP ~ L_i p0, Heywood 5.6)
%   indicated load L_i = (P_b + P_f) / (P_WOT + P_f),  P_WOT = restricted WOT torque x w (engine_torque_cached)
%   fuel flow     mdot = isfc(L_i) (P_b + P_f + P_p)                          when P_b > 0
%   isfc          = ep.isfc_kg_per_kWh (0.245, at the WOT AFR 12.8) x AFR_WOT / AFR(L_i): stoichiometric 14.7 below
%                   80 % load, WOT enrichment to 12.8 above 95 % (power mixture), linear between - fuel per unit air
%   coast / brake : deceleration fuel cut-off (DFCO, MaxxECU) -> 0; opts.dfco = false burns idle fuel instead
% Fuel conversion efficiency implied: 1 / (0.245 kg/kWh x 43 MJ/kg) = 0.34 at WOT, 0.39 at stoich - Heywood, Internal
% Combustion Engine Fundamentals ch. 15 range for SI engines at compression ratio 12 (CBR600RR 2006: 12.0:1).
% UNCALIBRATED: isfc / fmep are placeholders until MaxxECU logs (injector duty x flow rate) or a fuel-flow dyno pull exist.
%   F = fuelModelSI(res, veh)   F.fuel_kg, F.fuel_L, F.mdot_gps (per node), F.Pb_kW, F.load, F.bsfc_avg_gpkWh
if nargin < 3, opts = struct(); end
dfco = getfield_or(opts, 'dfco', true);
ep = veh.engine; g = 9.81; m = veh.mass_total; r = veh.wheel_radius; eta = veh.driveline.driveline_efficiency;
Crr = getfield_or(veh, 'rolling_resistance_coeff', 0); Iw = getfield_or(veh, 'wheel_inertia_kgm2', 0); Ie = getfield_or(veh.driveline, 'crank_inertia_kgm2', 0);
N = numel(res.V); dt = res.dt(:)'; V = res.V(:)'; ax = res.ax(:)'; rpm = max(res.rpm(:)', getfield_or(ep, 'idle_rpm', 1500));
gear = max(res.gear(:)', 1);
mEff = m + 4 * Iw / r^2 + eta * Ie * (gear_total_ratio(gear, veh.driveline) / r).^2;
[Fdown, Fdrag] = aero_forces(V, veh.aero, ax);
Ft = mEff .* ax + Fdrag + Crr * (m * g + Fdown);
w = rpm * 2 * pi / 60;
Pb = max(Ft, 0) .* V / eta;                                         % W at the crank
PW = engine_torque_cached(rpm, ep) .* w;                            % restricted WOT power at this rpm
Pf = engine_friction_torque(rpm, ep) .* w;
Li = min(max((Pb + Pf) ./ max(PW + Pf, 1), 0), 1);
Vd = ep.displacement_cc * 1e-6; p0 = getfield_or(ep, 'ambient_P0_Pa', 101325);
Pp = (1 - Li) * p0 * Vd / (4 * pi) .* w;
afrW = getfield_or(ep, 'afr', 12.8); afrS = 14.7;
afr = afrS + (afrW - afrS) * min(max((Li - 0.80) / 0.15, 0), 1);
isfc = ep.isfc_kg_per_kWh * afrW ./ afr / 3.6e6;                    % kg/J of indicated work
mdot = isfc .* (Pb + Pf + Pp);                                      % kg/s
if dfco, mdot(Pb <= 0) = 0; else, idle = Pb <= 0; mdot(idle) = isfc(idle) .* (Pf(idle) + Pp(idle)); end
seg = dt > 0;
F.fuel_kg = sum(mdot(seg) .* dt(seg));
rho = getfield_or(ep, 'gasoline_density_kg_per_L', 0.745); if strcmpi(getfield_or(ep, 'fuel', 'gasoline'), 'e85'), rho = getfield_or(ep, 'E85_density_kg_per_L', 0.781); end
F.fuel_L = F.fuel_kg / rho;
F.mdot_gps = mdot * 1000; F.Pb_kW = Pb / 1000; F.load = Li;
E = sum(Pb(seg) .* dt(seg)); F.bsfc_avg_gpkWh = 1000 * F.fuel_kg / max(E / 3.6e6, eps);
F.lap_m = sum(V(seg) .* dt(seg)); F.L_per_100km = F.fuel_L / (F.lap_m / 1e5);
end
