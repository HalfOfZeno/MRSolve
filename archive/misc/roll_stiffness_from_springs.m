function [LLTD_front, detail] = roll_stiffness_from_springs(spring_rate_F_lbin, ...
    spring_rate_R_lbin, motion_ratio_F, motion_ratio_R, track_front_m, track_rear_m, ...
    ARB_roll_rate_F_Nm_per_rad, ARB_roll_rate_R_Nm_per_rad)
%ROLL_STIFFNESS_FROM_SPRINGS Compute a REAL front-axle lateral-load-
% transfer-distribution fraction (LLTD_front) from actual spring rates,
% installation ratios, and track widths, instead of the neutral 0.50
% placeholder in vehicle_params_default.m.
%
%   LLTD_front = roll_stiffness_from_springs(kF_lbin, kR_lbin, MR_F, MR_R, ...
%                    trackF_m, trackR_m)
%   [LLTD_front, detail] = roll_stiffness_from_springs(..., ARB_F, ARB_R)
%
%   spring_rate_F_lbin, spring_rate_R_lbin : front/rear spring rate
%       [lb/in], e.g. from cane_creek_dbb225_springs.m (real family: 250
%       to 750 lb/in in 50 lb/in steps -- a value outside that range
%       still runs, but triggers a warning since it isn't a stocked part).
%   motion_ratio_F, motion_ratio_R : installation (motion) ratio at each
%       corner defined as SPRING travel / WHEEL travel (dx_spring/dz_wheel)
%       -- the same convention as the FSAE_Suspension_Sim project's damper
%       motion ratio (damper/wheel; e.g. 0.443 on its placeholder
%       bellcrank). With that definition wheel rate = spring rate * MR^2.
%       CORRECTED 2026-09-24 (solver code review): this line used to say
%       "wheel travel / spring travel", for which the formula would be
%       spring rate / MR^2 -- passing a ratio in that convention gives the
%       wrong LLTD. MUST be supplied (no safe default). Typical FSAE
%       pull/pushrod values are ~0.5-1.0.
%   track_front_m, track_rear_m : axle track widths [m] (default, if
%       omitted or empty: vehicle_params_default.m's track_front/_rear --
%       pass them explicitly to avoid the coupling).
%   ARB_roll_rate_F_Nm_per_rad, ARB_roll_rate_R_Nm_per_rad : optional,
%       default 0. Additional axle roll stiffness [Nm/rad] contributed by
%       an anti-roll bar, if fitted (add in the units your ARB stiffness
%       is already given in, converted to Nm/rad about the axle's roll
%       axis). Leave at 0 if no ARB, or if its rate isn't known yet.
%
%   LLTD_front : K_phi_F / (K_phi_F + K_phi_R), the fraction to assign to
%       veh.LLTD_front in vehicle_params_default.m (or a per-run override)
%       -- see that file's LLTD_front comment for the understeer/oversteer
%       sign convention.
%   detail     : struct with k_wheel_F/R [N/m], K_phi_spring_F/R [Nm/rad],
%       K_phi_total_F/R [Nm/rad] for inspection/debugging.
%
% DERIVATION (standard "two springs about a roll axis" model, e.g.
% Milliken & Milliken, "Race Car Vehicle Dynamics", ch. 18):
%   wheel rate      k_wheel = k_spring * MR^2                    [N/m]
%   axle roll rate  K_phi_spring = 0.5 * track^2 * k_wheel        [Nm/rad]
%       (each wheel sits track/2 from the centreline; a roll angle phi
%       deflects it by (track/2)*phi, giving a force k_wheel*(track/2)*phi
%       and a moment k_wheel*(track/2)^2*phi; two wheels -> 0.5*track^2*
%       k_wheel. Same formula as FSAE_Suspension_Sim's
%       computeRollStiffness.m, kept consistent on purpose.)
%   K_phi_total = K_phi_spring + K_phi_ARB (if fitted)
%   LLTD_front  = K_phi_total_F / (K_phi_total_F + K_phi_total_R)
%
% WHAT THIS DOES NOT MODEL (documented rather than silently assumed away):
%   - Tire vertical (ride) stiffness in series with the spring -- for
%     FSAE-typical spring rates this is a second-order correction; add it
%     here if it turns out to matter for your car.
%   - Chassis/frame torsional compliance -- assumed rigid, standard for
%     this class of point-mass lap-time model.
%   - Roll-centre height and its migration under roll (a KINEMATIC effect,
%     separate from roll STIFFNESS) -- that lives in FSAE_Suspension_Sim.
%     This function only distributes the SPRING/ARB roll stiffness, i.e.
%     the ELASTIC term of the Milliken load-transfer split; the GEOMETRIC
%     term is added separately in four_corner_loads.m from
%     veh.roll_center_height_front_m/_rear_m. So LLTD_front here is the
%     elastic split only, which is exactly how four_corner_loads.m uses it.
%
% See also: cane_creek_dbb225_springs.m, vehicle_params_default.m,
% tires/four_corner_loads.m.

if nargin < 6 || isempty(track_front_m) || isempty(track_rear_m)
    p = vehicle_params_default();
    if nargin < 5 || isempty(track_front_m), track_front_m = p.track_front; end
    if nargin < 6 || isempty(track_rear_m),  track_rear_m  = p.track_rear;  end
end
if nargin < 7 || isempty(ARB_roll_rate_F_Nm_per_rad), ARB_roll_rate_F_Nm_per_rad = 0; end
if nargin < 8 || isempty(ARB_roll_rate_R_Nm_per_rad), ARB_roll_rate_R_Nm_per_rad = 0; end

if isempty(motion_ratio_F) || isempty(motion_ratio_R)
    error('roll_stiffness_from_springs:missingMotionRatio', ...
        ['motion_ratio_F/R must be supplied explicitly (no safe default -- ' ...
         'wheel rate scales with MR^2). Use the solved value from the ' ...
         'suspension-kinematics project once available.']);
end

valid_rates = 250:50:750; % Cane Creek DBB2.25 family, see cane_creek_dbb225_springs.m
onCatalog = @(k) min(abs(k - valid_rates)) <= 1.0;   % 1 lb/in tolerance: unit round-trips (N/mm <-> lb/in)
if ~onCatalog(spring_rate_F_lbin)
    warning('roll_stiffness_from_springs:offCatalogFront', ...
        'Front spring rate %.1f lb/in is not a stocked Cane Creek DBB2.25 part (250:50:750).', ...
        spring_rate_F_lbin);
end
if ~onCatalog(spring_rate_R_lbin)
    warning('roll_stiffness_from_springs:offCatalogRear', ...
        'Rear spring rate %.1f lb/in is not a stocked Cane Creek DBB2.25 part (250:50:750).', ...
        spring_rate_R_lbin);
end

lbin_to_Nm = 175.1268; % 1 lbf/in = 175.1268 N/m

k_wheel_F = (spring_rate_F_lbin * lbin_to_Nm) * motion_ratio_F^2; % N/m
k_wheel_R = (spring_rate_R_lbin * lbin_to_Nm) * motion_ratio_R^2; % N/m

K_phi_spring_F = 0.5 * track_front_m^2 * k_wheel_F; % Nm/rad
K_phi_spring_R = 0.5 * track_rear_m^2  * k_wheel_R; % Nm/rad

K_phi_total_F = K_phi_spring_F + ARB_roll_rate_F_Nm_per_rad;
K_phi_total_R = K_phi_spring_R + ARB_roll_rate_R_Nm_per_rad;

LLTD_front = K_phi_total_F / (K_phi_total_F + K_phi_total_R);

detail = struct();
detail.k_wheel_F = k_wheel_F;
detail.k_wheel_R = k_wheel_R;
detail.K_phi_spring_F = K_phi_spring_F;
detail.K_phi_spring_R = K_phi_spring_R;
detail.K_phi_total_F = K_phi_total_F;
detail.K_phi_total_R = K_phi_total_R;

end
