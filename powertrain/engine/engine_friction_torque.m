function [T_fric, S_p] = engine_friction_torque(rpm, ep)
%ENGINE_FRICTION_TORQUE Friction torque loss [N*m] (added 2026-09-24,
% restrictor-model upgrade -- see THEORY_AND_DESIGN_GUIDE.md sec.8.1).
%
%   [T_fric, S_p] = engine_friction_torque(rpm, ep)
%
% Modeled as a friction mean-effective-pressure (FMEP) linear in mean
% piston speed, a standard high-revving-SI-engine correlation:
%
%   S_p(RPM)   = 2 * stroke * RPM/60                      [m/s]
%   fmep(RPM)  = ep.friction_fmep_a_bar + ep.friction_fmep_b_bar_per_mps * S_p   [bar]
%   T_fric     = fmep * 1e5 * Vd / (4*pi)                  [N*m]
%
% The 1e5 converts bar->Pa; the *Vd/(4*pi) is the standard MEP->torque
% relation for a 4-stroke engine (one power stroke per 4*pi radians of
% crank rotation) -- the SAME form used for the extra pumping-work term
% in restrictor_model.m, just a different mean effective pressure.
%
% This is what lets engine_torque_restricted.m split T_ind = T_unrestricted
% + T_fric and scale only the INDICATED part by delivered air, rather
% than de-rating friction along with airflow (the old model's error --
% friction doesn't go away just because the engine is being starved of
% air by the restrictor).
%
% ep.friction_fmep_a_bar/_b_bar_per_mps (defaults 0.40 bar, 0.06
% bar/(m/s)) and ep.stroke_m (0.0425 m) are placeholders -- see
% engine_params_default.m and THEORY_AND_DESIGN_GUIDE.md sec.18.

S_p = 2 * ep.stroke_m .* rpm / 60;                          % mean piston speed [m/s]
fmep_Pa = (ep.friction_fmep_a_bar + ep.friction_fmep_b_bar_per_mps .* S_p) * 1e5;
Vd = ep.displacement_cc * 1e-6;                             % m^3
T_fric = fmep_Pa .* Vd / (4*pi);

end
