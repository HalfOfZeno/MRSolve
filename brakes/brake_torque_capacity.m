function [F_front_hw, F_rear_hw] = brake_torque_capacity(veh)
%BRAKE_TORQUE_CAPACITY Max longitudinal force ONE AXLE's brake hardware
% (both wheels, identical hardware assumed) can generate, independent of
% speed -- the physical caliper/pad/rotor/master-cylinder ceiling that
% sits ALONGSIDE (not instead of) the tire-grip ceiling everywhere else
% in this codebase computes braking capacity from.
%
%   [F_front_hw, F_rear_hw] = brake_torque_capacity(veh)
%
%   API CHANGE (2026-09-24): this used to return ONE per-axle value for
%   identical front/rear hardware. It now returns [front, rear]; a call
%   with a single output gets the FRONT value and a one-time warning.
%
%   Returns the per-AXLE hardware ceiling [N at the tyres] for the front and
%   rear circuits separately. FSAE Rules 2027 V1.0 T.3.1.3/T.3.1.4 require
%   two independent hydraulic circuits; on a typical FSAE pedal box each
%   circuit has its own master cylinder on a balance bar, so each MC only
%   sees ITS SHARE of the pedal-rod force:
%     veh.brake_MC_layout = 'balance_bar' (default): front MC gets
%         veh.brake_balance_bar_front of the rod force, rear gets the rest
%     veh.brake_MC_layout = 'tandem': one tandem MC, the FULL rod force
%         pressurises both circuits
%   FIX (2026-09-24 solver code review, finding L10): the previous version
%   sent the full rod force into each circuit (the tandem case) for a
%   balance-bar car, overstating capacity about 2x, and its identical
%   front/rear hardware implied a 50/50 hydraulic bias that contradicted
%   veh.brake_bias_front. The default balance-bar split is now
%   brake_bias_front itself (equal MC bores + identical calipers/rotors ->
%   hydraulic bias = balance-bar split), so the hardware and the tyre-model
%   bias agree. Optional veh.brake_MC_bore_rear_in for different bores.
%
% Added 2026-09-23 (gap 2 of the 5-item completeness menu) now that real
% Wilwood GP200 caliper data is on file (vehicle/wilwood_gp200_caliper.m)
% -- see that file's header for why this check didn't exist before.
%
% Chain: driver pedal force -> pedal-ratio-multiplied rod force -> line
% pressure at the master cylinder bore -> clamp force at EACH caliper
% (2 pistons, one per pad) -> friction force at the pad -> torque at the
% effective rotor radius -> force at the tire contact patch (divide by
% loaded wheel radius):
%
%   P_line              = (F_pedal_max * pedal_ratio) / MC_bore_area
%   F_clamp_per_caliper = P_line * piston_area_m2 * 2      (2 pads/caliper)
%   F_friction_per_cal  = F_clamp_per_caliper * pad_mu
%   T_per_wheel         = F_friction_per_cal * r_effective
%   T_axle              = 2 * T_per_wheel                  (both wheels,
%                         SAME hardware assumed -- see below)
%   F_axle_max_hw       = T_axle / wheel_radius
%
% SIMPLIFICATIONS (flagged explicitly, consistent with this codebase's
% established pattern of real-data hooks + documented placeholders):
%   - Identical caliper/pad/rotor hardware assumed front AND rear (the
%     Wilwood GP200 datasheet's own pitch -- "one caliper part works
%     front/rear/left/right"); the two circuits differ only through the
%     balance-bar split and optional separate MC bores (see above).
%   - No brake fade / thermal derating (pad mu assumed constant with
%     temperature) -- a real concern over a ~22 km Endurance run, not
%     modeled here.
%   - No ABS / no per-wheel independent modulation -- consistent with
%     the fixed-bias brake model build_ggv.m already uses.
%   - veh.brake_pedal_force_max_N, brake_pedal_ratio, brake_MC_bore_in,
%     brake_pad_mu, and brake_rotor_diam_in are ALL placeholders (see
%     vehicle/vehicle_params_default.m) pending real team-measured/
%     specified values -- only the caliper piston area (real Wilwood
%     GP200 hardware) is verified real data.
%
% See also: vehicle/wilwood_gp200_caliper.m, build_ggv.m, build_ggv_surface.m.

cal = wilwood_gp200_caliper();

layout = 'balance_bar';
if isfield(veh, 'brake_MC_layout') && ~isempty(veh.brake_MC_layout), layout = veh.brake_MC_layout; end
barF = veh.brake_bias_front;
if isfield(veh, 'brake_balance_bar_front') && ~isempty(veh.brake_balance_bar_front), barF = veh.brake_balance_bar_front; end
boreF_in = veh.brake_MC_bore_in;
boreR_in = boreF_in;
if isfield(veh, 'brake_MC_bore_rear_in') && ~isempty(veh.brake_MC_bore_rear_in), boreR_in = veh.brake_MC_bore_rear_in; end

F_pedal_rod = veh.brake_pedal_force_max_N * veh.brake_pedal_ratio;
switch lower(layout)
    case 'balance_bar'
        rodF = barF * F_pedal_rod;  rodR = (1 - barF) * F_pedal_rod;
    case 'tandem'
        rodF = F_pedal_rod;         rodR = F_pedal_rod;
    otherwise
        error('brake_torque_capacity:badLayout', 'veh.brake_MC_layout must be ''balance_bar'' or ''tandem''.');
end

r_eff = (veh.brake_rotor_diam_in * 0.0254 / 2) * veh.brake_rotor_eff_radius_frac;
F_front_hw = axleForce(rodF, boreF_in, cal, veh.brake_pad_mu, r_eff, veh.wheel_radius);
F_rear_hw  = axleForce(rodR, boreR_in, cal, veh.brake_pad_mu, r_eff, veh.wheel_radius);
persistent warnedSingle
if nargout < 2 && isempty(warnedSingle)
    warning('brake_torque_capacity:twoOutputs', ...
        'brake_torque_capacity now returns [front, rear] axle capacities; a single output is the FRONT axle only.');
    warnedSingle = true;
end
end

function F = axleForce(rodForce, bore_in, cal, pad_mu, r_eff, r_wheel)
MC_area_m2 = pi/4 * (bore_in * 0.0254)^2;
P_line = rodForce / MC_area_m2;                          % Pa
F_clamp_per_caliper = P_line * cal.piston_area_m2 * 2;   % opposed pistons, 2 pads
T_per_wheel = F_clamp_per_caliper * pad_mu * r_eff;
F = 2 * T_per_wheel / r_wheel;                           % both wheels of the axle
end
