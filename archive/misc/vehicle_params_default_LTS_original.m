function p = vehicle_params_default()
%VEHICLE_PARAMS_DEFAULT Default vehicle parameters for the FSAE Lap Time
% Simulation (LTS) tool.
%
% Wheelbase and track widths below come from the SAME wheel-centre
% hardpoints the FSAE_Suspension_Sim kinematics project solves
% (config/deriveVehicleGeometry.m there): wheelbase = rear wheel-centre X
% minus front wheel-centre X, track = 2*|wheel-centre Y| per axle. CHANGED
% 2026-09-24 (solver code review finding L6/S5/S9): this file used to
% take the wheelbase straight from the rear ball-joint X (1530 mm) with the
% front axle implicitly at X = 0 (the front ball joints actually sit at
% X = 10-15 mm), and the tracks from ball-joint Y (1.06/1.00 m) -- 12%
% narrower than the tracks the kinematics project uses, i.e. 12% more
% lateral load transfer than the real car. One geometry source now; if the
% hardpoints move, update both projects together (or read the Susp-Sim
% export, metrics/exportVehicleDynamicsForLTS.m there).
%
% Mass, CG height, weight distribution, and brake bias are NOT in the
% hardpoint set and remain PLACEHOLDERS pending team-supplied values.
% (FSAE_Suspension_Sim's config/vehicleParams.m currently holds different
% placeholders -- 290 kg total, 280 mm CG height, same 0.46 front -- set
% both from the same measured numbers once the car is weighed.)
%
% Rule citations: FSAE Rules 2027 Version 1.0 (1 Sept 2026), Google Drive
% FSAE -> 01 Rules & Compliance.

p = struct();

%% Mass properties (placeholders -- not in equations.txt)
p.mass_car          = 230;     % kg, car w/o driver (placeholder, TBD by team)
p.mass_driver        = 75;     % kg, driver mass (placeholder)
p.mass_total         = p.mass_car + p.mass_driver;

p.weight_dist_front  = 0.46;   % fraction of static weight on front axle (placeholder)
p.cg_height          = 0.30;   % m, CG height above ground (placeholder)

% yaw_inertia is a genuine, deliberate exception to "every field gets
% wired in" (2026-09-22 cleanup pass): it has NO consumer anywhere in
% this codebase, unlike brake_bias_front/tp.ellipse_exp which were small,
% self-contained fixes. Izz only matters for a TRANSIENT yaw-plane
% (bicycle-model or full 2-track) equations-of-motion solver -- slip
% angles, cornering stiffness, yaw acceleration, an ODE integrator -- a
% fundamentally different architecture from this quasi-steady-state
% point-mass solver, not a parameter this solver could start consuming
% with a local fix. Left as a placeholder on purpose; ask explicitly if
% you want that transient model built as its own project.
p.yaw_inertia        = 110;    % kg*m^2, Izz (placeholder, no consumer -- see above)

%% Lateral load transfer distribution (LLTD) -- the handling-balance knob.
% LLTD_front is the front axle's share of the ELASTIC lateral load
% transfer, i.e. the front/rear ROLL-STIFFNESS distribution (springs +
% ARBs) -- the quantity a team tunes by choosing front vs. rear spring
% rates and anti-roll bars, and what sim/roll_stiffness_from_springs.m and
% FSAE_Suspension_Sim's roll-stiffness split compute. The GEOMETRIC part
% of the transfer (through the roll centres) is added separately, so the
% TOTAL front share of lateral load transfer differs from LLTD_front
% whenever the roll centres are above ground: build_ggv.m reports it as
% ggv.LLTD_total_front (0.481 for the defaults). CLARIFIED 2026-09-24
% (review R1-L5: this comment used to call LLTD_front the TOTAL share).
% See tires/four_corner_loads.m for the full derivation. Rule of thumb, on
% the TOTAL share:
%   LLTD_total_front > weight_dist_front -> front axle proportionally more
%       loaded in a corner than its static share -> UNDERSTEER tendency
%   LLTD_total_front < weight_dist_front -> OVERSTEER tendency
% 0.50 is a neutral placeholder -- this is the single highest-value number
% to tune once suspension is designed, and the one build_ggv.m's
% balance_indicator output is built around.
%
% Real spring hardware is on file (Cane Creek DBB2.25 coilovers with the
% Ohlins TTX25 MkII dampers -- vehicle/cane_creek_dbb225_springs.m), and
% FSAE_Suspension_Sim exports a roll-stiffness split from it (0.463 today;
% vehicle/import_susp_sim_export.m reads it). LLTD_front deliberately stays
% at 0.50 here until that project's bellcrank/pushrod geometry is real:
% its placeholder bellcranks extend the damper in bump (its own V.3.1.1
% check fails), so the exported motion ratio is not yet meaningful. Then
% either import the export, or compute it directly with:
%   LLTD_front = roll_stiffness_from_springs(kF_lbin, kR_lbin, MR_F, MR_R, ...
%                    p.track_front, p.track_rear);
% and overwrite this placeholder. See sim/roll_stiffness_from_springs.m
% for the full derivation and what it does/doesn't account for.
p.LLTD_front         = 0.50;   % placeholder, TBD once springs/ARBs+motion ratios are known

%% Roll-center heights -- geometric vs. elastic lateral load transfer split
% (added 2026-09-23). Real lateral load transfer has TWO physically
% distinct paths: a GEOMETRIC one that runs straight through each axle's
% own roll centre (fixed by suspension linkage geometry -- control-arm
% angles -- and NOT affected by spring/ARB stiffness at all), and an
% ELASTIC one that runs through body roll reacted by the springs/ARBs
% (this is what LLTD_front actually represents). Until now,
% tires/four_corner_loads.m lumped 100% of lateral transfer into the
% elastic term (equivalent to assuming both roll centres sit AT GROUND
% LEVEL, h_RC=0) -- a workable single-term simplification, but one that
% can't represent a real, common FSAE situation where front and rear roll
% -centre heights genuinely differ (typically front lower than rear on a
% double-wishbone car), which shifts part of the front/rear balance by a
% fixed geometric amount LLTD_front/ARB tuning can never move.
%
% Setting both to 0.0 m makes the two-term formula in
% four_corner_loads.m collapse identically back to the original
% single-term (100%-elastic) model. See four_corner_loads.m's header for
% the full derivation, the honest limitation (total mass is used for the
% elastic term rather than a true sprung-mass-only split, since this
% codebase does not model sprung/unsprung mass separately anywhere --
% this slightly overstates unsprung mass's elastic contribution, a
% small, bounded error consistent with this project's existing fidelity
% level), and why this is judged a net-positive, opt-in change rather
% than something to skip.
% UPDATED 2026-09-24 (solver code review, one geometry source): the
% static roll-centre heights now come from the same hardpoints as the
% wheelbase/tracks below -- FSAE_Suspension_Sim runRollSweep(hp, 0, 0),
% exported by its metrics/exportVehicleDynamicsForLTS.m (roll centre
% measured from the moving ground plane under the tyre contact patches).
% Set both to 0 to recover the original single-term (all-elastic) model.
p.roll_center_height_front_m = 0.0378;  % m, from the suspension hardpoints (static, ride height)
p.roll_center_height_rear_m  = 0.0483;  % m, from the suspension hardpoints (static, ride height)

%% Geometry -- from the suspension hardpoints' wheel centres (see header)
p.wheelbase          = 1.520;  % m, rear minus front wheel-centre X (1520 mm). Rule V.1.2 requires
                                % >= 1525 mm: this hardpoint set is 5 mm SHORT -- build_vehicle.m
                                % warns. A design finding, not a code error: move the rear
                                % pickups back (or the front forward) before the design freezes
                                % (the wheel-centre X itself is still a placeholder there).
p.track_front        = 1.200;  % m, 2 x front wheel-centre Y (600 mm)
p.track_rear         = 1.180;  % m, 2 x rear wheel-centre Y (590 mm)
                                % track ratio = 1.180/1.200 = 98.3% (rule V.1.3.2 min 75%: OK)
p.wheel_radius       = 0.2286; % m, 9.0 in loaded radius (placeholder). NOTE: 9.0 in is an
                                % ~18 in OD tyre (10 in wheel class); the Hoosier 20.5x7.0-13 named
                                % in tires/tire_params_default.m is ~0.25-0.26 m loaded -- confirm
                                % which wheel/tyre the car runs. Rule V.4.1: wheel dia >= 203.2 mm.

%% Rotating inertia and rolling resistance (added 2026-09-24, solver code
% review finding L14 -- the longitudinal equation of motion had no rotating
% inertia and no rolling resistance at all). Both enter
% sim/solve_ax_limits.m / solve_ay_limit.m; set to 0 to recover the old
% behaviour.
%   * wheel_inertia_kgm2: spin inertia of ONE wheel assembly (tyre + rim +
%     hub + rotor + half-shaft share) about its axle. Adds I/r^2 of
%     equivalent mass per wheel (4*0.20/0.2286^2 = 15 kg here, ~5% of the
%     car). The engine-side inertia is veh.driveline.crank_inertia_kgm2.
%   * rolling_resistance_coeff: F_rr = Crr * (m*g + downforce).
p.wheel_inertia_kgm2       = 0.20;   % kg*m^2 per wheel assembly (PLACEHOLDER, typical FSAE 0.15-0.35)
p.rolling_resistance_coeff = 0.015;  % - (PLACEHOLDER, racing slick on asphalt ~0.010-0.020)

p.drive_layout       = 'RWD';  % CBR600RR chain final drive -> rear wheel drive assumed

%% Brake balance
% Fraction of total brake force sent to the FRONT axle by a fixed
% mechanical proportioning valve (no ABS/electronic bias control
% modeled). This now genuinely drives ax_brake_max in sim/build_ggv.m and
% sim/build_ggv_surface.m: the achievable total braking force is capped
% by whichever axle reaches its own tire-grip limit first under this
% fixed ratio, not by an idealized "sum of both axles' independent max"
% (see sim/solve_ax_limits.m for the full derivation). 0.62
% is a reasonable placeholder starting point (front typically carries
% more of the brake bias since braking transfers load forward) -- tune
% once the team has a real master-cylinder/caliper-piston-area ratio, and
% check ggv.brake_binding_front / ggv.brake_bias_utilization (from
% build_ggv.m) to see which axle is actually limiting at race speeds.
% (Solved by bisection in sim/solve_ax_limits.m since 2026-09-24.)
p.brake_bias_front   = 0.62;   % fraction of brake force to front axle (placeholder value, real physics)

%% Brake system hardware torque capacity (added 2026-09-23, gap 2 of the
% 5-item completeness menu). Placeholder pedal/line-pressure inputs
% combined with REAL Wilwood GP200 caliper data
% (vehicle/wilwood_gp200_caliper.m) so sim/brake_torque_capacity.m can
% check whether the physical brake hardware -- not just tire grip -- can
% generate the deceleration build_ggv.m/build_ggv_surface.m predict. See
% wilwood_gp200_caliper.m's header for why this check didn't exist
% before (it needed a real line-pressure number, which needed a real
% caliper). Only the piston-area side of this chain is real hardware
% data; the rest are placeholders pending team-measured values.
p.brake_pedal_force_max_N = 668;    % N (~150 lbf), placeholder max driver pedal input
p.brake_pedal_ratio        = 5.0;   % placeholder pedal mechanical advantage (typical FSAE 4:1-6:1)
p.brake_MC_bore_in         = 0.700; % in, placeholder master-cylinder bore diameter
p.brake_pad_mu             = 0.45;  % placeholder friction coefficient, BP-28-class racing pad compound
p.brake_rotor_diam_in      = 10.00; % in, placeholder rotor OD (mid-range of the Wilwood GP200's
                                     % 8.00-11.00 in mounting table, vehicle/wilwood_gp200_caliper.m)
p.brake_rotor_eff_radius_frac = 0.90; % placeholder: effective friction radius as a fraction of rotor OD/2
% Master-cylinder layout (rule T.3.1.3: two independent hydraulic circuits).
% 'balance_bar' = one MC per circuit on a pedal balance bar, each MC sees
% its share of the rod force; 'tandem' = one tandem MC, full rod force on
% both circuits. See sim/brake_torque_capacity.m (finding L10).
p.brake_MC_layout          = 'balance_bar';     % placeholder pedal-box layout
p.brake_balance_bar_front  = [];  % front share of rod force; [] = follow brake_bias_front (equal
                                  % bores + identical calipers -> hydraulic bias = bar split)

%% Static camber (SAE per-wheel sign: negative = top of the tyre leaning
% toward the car's centreline, the typical FSAE setting). See
% tires/camber_toward_turn.m and tire_peak_forces.m for how it (plus body
% roll, below) becomes each tyre's camber thrust.
p.static_camber_front_deg = -1.5;  % deg, placeholder typical FSAE static front camber
p.static_camber_rear_deg  = -1.0;  % deg, placeholder typical FSAE static rear camber
% Camber IN ROLL (added 2026-09-24, independent review R3-L8): each wheel's
% camber to the ground changes with body roll phi = roll_gradient*|ay|/g
% by +coeff*phi on the outside wheel and -coeff*phi on the inside one
% (tires/camber_toward_turn.m). The coefficients come from the suspension
% hardpoints (FSAE_Suspension_Sim runRollSweep, 1 = wheel rigid to the
% body); the roll gradient depends on springs/ARBs/motion ratios, whose
% bellcrank geometry is still placeholder there (it predicts ~2.6 deg/g
% with a damper that extends in bump), so a typical FSAE value is used.
p.roll_camber_coeff_front = 0.648;  % deg camber-to-ground per deg roll (from the hardpoints)
p.roll_camber_coeff_rear  = 0.598;  % deg camber-to-ground per deg roll (from the hardpoints)
p.roll_gradient_deg_per_g = 1.0;    % deg of body roll per g (PLACEHOLDER, typical FSAE 0.5-1.5)

%% Overall width envelope (for racing-line track-limit calculations)
% Widest point of the physical car (tires + bodywork), used by
% track/optimize_racing_line.m to keep the optimized path a safe margin
% inside the track edges and by track/tracks_fsae.m for the skidpad CG
% path radius -- NOT used anywhere in the vehicle dynamics itself. Placeholder: max axle track width plus a 150 mm allowance for
% tire sidewall bulge and bodywork overhang. Replace with the real
% bodywork envelope once it exists.
p.tire_section_width_m = 0.190;    % m, tyre section width (PLACEHOLDER; FSAE_Suspension_Sim uses the same 190 mm)
p.overall_width_allowance_m = p.tire_section_width_m + 0.02;  % m, two tyre half-widths + sidewall bulge beyond
                                     % the wheel-centre track (was a flat 0.15 m, narrower than the tyres
                                     % themselves -- review R3-L4); add bodywork overhang if it is wider
p.overall_width_m    = max(p.track_front, p.track_rear) + p.overall_width_allowance_m; % m, placeholder
                                     % (build_vehicle.m re-derives it when tracks are overridden;
                                     % also sets the skidpad CG path in track/tracks_fsae.m)

end
