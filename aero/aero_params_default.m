function ap = aero_params_default()
%AERO_PARAMS_DEFAULT Placeholder aerodynamic parameters.
% Rule refs: T.7 (Aerodynamic Devices), T.7.1.2 no powered aero.

ap = struct();

ap.CL   = 2.2;     % total downforce coefficient (car+wings), placeholder
ap.CD   = 1.0;     % total drag coefficient, placeholder
ap.A    = 1.0;     % m^2, frontal area, placeholder
ap.CoP_front_frac = 0.45; % fraction of total aero downforce acting on the front axle (placeholder)

ap.rho_air = 1.225; % kg/m^3, air density (sea level, 15 degC). Override for altitude/temp.

% --- Ride-height / pitch sensitivity (added 2026-09-23, gap 5 of the ---
% --- 5-item completeness menu) ---
% This codebase has no suspension-travel state (no spring/damper model,
% no ride-height variable), so instead of fabricating an intermediate
% "ride height in mm" that could never be calibrated against anything
% real, CL/CD are made directly sensitive to longitudinal acceleration
% ax -- a proxy for pitch attitude (braking dive = nose-down, corner-exit
% squat = nose-up) that this solver already computes everywhere. See
% aero_forces.m for exactly how this is applied:
%   CL_eff = CL * (1 + pitch_sensitivity_CL_per_g * ax/g)
%   CD_eff = CD * (1 + pitch_sensitivity_CD_per_g * ax/g)
% Both are 0 by DEFAULT (OFF), matching this codebase's established
% pattern of "real-data hooks with a neutral placeholder until a team
% supplies data" (see e.g. driveline_params_default.m's diff comments).
% Ground-effect sensitivity is genuinely car-specific -- sign AND
% magnitude depend on undertray/diffuser/splitter design a placeholder
% number would just be guessing at -- so unlike CL/CD/A above (generic
% but nonzero placeholders), leaving these at exactly 0 avoids injecting
% an unverifiable bias into every result by default. Set them once you
% have a real ride-height sensitivity (from a CFD or wind-tunnel
% ride-height sweep, converted through an assumed effective pitch
% stiffness, or empirically calibrated against track data).
ap.pitch_sensitivity_CL_per_g = 0;  % placeholder, OFF by default -- see above
ap.pitch_sensitivity_CD_per_g = 0;  % placeholder, OFF by default -- see above

% --- Ride-height map and rear wing (14 Oct 2026) ---
% The suite now has the suspension travel (tires/heave_travel.m), so the
% coefficients can be a MAP over front / rear ride height (aero/aeroMap.m)
% that the lap sim converges with the downforce (aero/aero_converged.m).
% The default map is FLAT (the constants above at every height) for the
% reason given above - ground-effect sensitivity is car-specific; see
% aero/aeroMapExample.m for a typical shape and `car.aero.map =
% aeroMapExample(car.aero)` to switch it on; replace with CFD / wind-tunnel
% data (grids in mm, matrices indexed (front, rear)).
ap.rideHeightFront_mm = 35;   % PLACEHOLDER static ride height of the front aero reference (driver aboard)
ap.rideHeightRear_mm  = 45;   % PLACEHOLDER
ap.map = struct('enabled', true, 'hF_mm', [0 100], 'hR_mm', [0 100], 'ClA', ap.CL * ap.A * ones(2), ...
    'CdA', ap.CD * ap.A * ones(2), 'CoP', ap.CoP_front_frac * ones(2), 'source', 'flat (constants at every ride height)');
% rear wing angle as a SETUP variable: linear sensitivities about ref_deg
% (PLACEHOLDER, typical single-element FSAE rear wing); at ref_deg the
% constants above apply unchanged
ap.rearWing = struct('angle_deg', 8, 'ref_deg', 8, 'dClA_per_deg', 0.04, 'dCdA_per_deg', 0.012, 'dCoP_per_deg', -0.006);

end
