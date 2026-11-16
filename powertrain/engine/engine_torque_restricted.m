function [T_rest, T_unrest, ratio, diag] = engine_torque_restricted(rpm, ep)
%ENGINE_TORQUE_RESTRICTED Restrictor-limited torque curve [N*m].
%   [T_rest, T_unrest, ratio, diag] = engine_torque_restricted(rpm, ep)
%
% Three ways to get this curve, checked in this order:
%
%   1. REAL RESTRICTED DYNO DATA (ep.dyno_restricted_csv_path). If that
%      CSV exists, it was measured WITH the FSAE intake restrictor
%      already installed, so it already IS T_restricted -- used
%      DIRECTLY, no restrictor model applied on top. T_unrest/ratio come
%      back as NaN (not knowable in this mode); diag is an empty struct.
%      UNCHANGED by the 2026-09-24 rebuild below -- this bypass still
%      skips the restrictor model entirely, exactly as before.
%
%   2. LEGACY ANALYTICAL MODEL (ep.legacy_restrictor_model = true). The
%      pre-2026-09-24 model, kept VERBATIM (byte-for-byte the same
%      arithmetic) so old results remain exactly reproducible:
%        T_restricted(RPM) = T_unrestricted(RPM) * min(1, mdot_max/mdot_demand(RPM))
%      with mdot_max from ep.restrictor_Cd_eff (single lumped coefficient)
%      and mdot_demand from a flat ep.intake_VE at ambient density. This
%      is a hard step at the choke point and de-rates friction/pumping
%      along with airflow -- see THEORY_AND_DESIGN_GUIDE.md sec.8.1/18
%      for why the model below (2) replaces it as the default.
%
%   3. NEW QUASI-STEADY EQUILIBRIUM MODEL (default, REBUILT 2026-09-24).
%      Combines restrictor_model.m's per-RPM manifold-pressure
%      equilibrium with a friction/pumping-aware torque split:
%        T_ind_stock   = T_unrestricted + T_fric              (engine_friction_torque.m)
%        T_ind_actual  = (mdot_actual / (isfc/3600*afr)) * 1000 / omega   [invert ISFC/AFR
%                         at the ACTUAL delivered air flow -- this is what
%                         "how much air did we get" converts back into
%                         indicated torque via]
%        T_restricted  = T_ind_actual - T_fric - (p0 - p_man)*Vd/(4*pi)
%      diag carries p_man_Pa/mdot_actual_kgps/mdot_choked_kgps for anyone
%      who wants the intermediate equilibrium state (e.g. plotting
%      manifold pressure vs RPM).
%
% This is the "Powertrain (CBR600RR) torque curve" input required by the
% lap sim, already de-rated for the mandatory FSAE intake restrictor
% (rule IC.2.4) -- use engine_torque_restricted, not the unrestricted
% curve, everywhere in the vehicle/driveline/lap-sim code. It returns
% CRANK torque in every mode (the CSV backing cbr600rr_torque_unrestricted.m
% is itself already crank-referenced, per its own provenance -- see
% engine_params_default.m -- so nothing here divides by a drivetrain
% efficiency a second time; `driveline_efficiency` in
% wheel_force_at_speed.m is the CAR's own driveline loss, a separate,
% later multiplication).

rpm = max(rpm, 1); % avoid div-by-zero at rpm=0
diag = struct();

use_restricted_dyno = isfield(ep, 'dyno_restricted_csv_path') && ...
    ~isempty(ep.dyno_restricted_csv_path) && isfile(ep.dyno_restricted_csv_path);

if use_restricted_dyno
    T_rest   = dyno_torque_restricted(rpm, ep);
    T_unrest = NaN(size(T_rest));  % not measured/available in this mode
    ratio    = NaN(size(T_rest));  % restrictor de-rating isn't decomposed out

elseif isfield(ep, 'legacy_restrictor_model') && ep.legacy_restrictor_model
    % --- Verbatim pre-2026-09-24 model, for exact reproducibility ---
    T_unrest = cbr600rr_torque_unrestricted(rpm, ep);

    gamma = 1.4;
    R_air = 287; % J/(kg*K)
    d = ep.restrictor_d_mm / 1000;
    A = pi/4 * d^2;
    choke_fn = (2/(gamma+1))^((gamma+1)/(2*(gamma-1)));
    mdot_max = ep.restrictor_Cd_eff * A * ep.ambient_P0_Pa * ...
               sqrt(gamma/(R_air*ep.ambient_T0_K)) * choke_fn;
    mdot_max = mdot_max * ones(size(rpm));

    rho_amb = ep.ambient_P0_Pa / (R_air * ep.ambient_T0_K);
    Vd = ep.displacement_cc * 1e-6;
    mdot_demand = ep.intake_VE .* rho_amb .* Vd .* (rpm ./ 120);

    ratio  = min(1, mdot_max ./ max(mdot_demand, eps));
    T_rest = T_unrest .* ratio;
    diag.mode = 'legacy';

else
    % --- New quasi-steady equilibrium model (default) ---
    T_unrest = cbr600rr_torque_unrestricted(rpm, ep);
    [p_man, mdot_actual, mdot_choked] = restrictor_model(rpm, ep);
    T_fric = engine_friction_torque(rpm, ep);

    omega = rpm .* 2*pi/60;
    T_ind_actual = (mdot_actual ./ (ep.isfc_kg_per_kWh/3600 .* ep.afr)) .* 1000 ./ omega;
    Vd = ep.displacement_cc * 1e-6;
    T_pump_extra = (ep.ambient_P0_Pa - p_man) .* Vd ./ (4*pi);

    T_rest = T_ind_actual - T_fric - T_pump_extra;
    T_rest = max(T_rest, 0);
    ratio  = T_rest ./ max(T_unrest, eps);

    diag.mode = 'equilibrium';
    diag.p_man_Pa = p_man;
    diag.mdot_actual_kgps = mdot_actual;
    diag.mdot_choked_kgps = mdot_choked;
end

% 16 Nov 2026 (intake / exhaust rev B, D4): a SENSITIVITY hook. ep.torqueScale scales the restricted curve: a scalar,
% or struct('rpm', [...], 'scale', [...]) interpolated linearly (1 outside the table). Absent = unchanged (bit-for-bit).
% engine_torque_cached keys its table on the whole ep, so a scaled engine gets its own table.
if isfield(ep, 'torqueScale') && ~isempty(ep.torqueScale)
    T_rest = T_rest .* torqueScaleAt(rpm, ep.torqueScale);
end

end

function s = torqueScaleAt(rpm, ts)
if isnumeric(ts), s = ts; return, end
s = interp1(ts.rpm(:), ts.scale(:), rpm, 'linear', 1);
end
