function ep = engine_params_default()
%ENGINE_PARAMS_DEFAULT Honda CBR600RR (2006, PC37/PC37A) engine parameters
% plus the FSAE mandatory intake restrictor.
%
% Stock specs (source: manufacturer claims / Wikipedia, 2006 model):
%   Displacement      : 599 cc, inline-4, 4-stroke
%   Bore x Stroke     : 67.0 mm x 42.5 mm
%   Compression ratio : 12.0:1
%   Claimed peak power: 87 kW (117 bhp) @ 13,000 rpm
%   Claimed peak torque: 64 N*m (47 lbf*ft) @ 11,000 rpm
%   Redline           : ~15,500 rpm
%
% Rule refs:
%   IC.1.1.1.b   max combined displacement 710 cc  -> 599 cc is compliant
%   IC.2.4.3.a   max restrictor diameter, gasoline = 20.0 mm
%   IC.2.4.3.b   max restrictor diameter, E85      = 19.0 mm
%   IC.2.4.2.a   NA sequence: throttle body -> restrictor -> engine

ep = struct();

ep.displacement_cc  = 599;
ep.redline_rpm       = 15500;
ep.idle_rpm          = 1300;
ep.min_usable_rpm    = 4000;   % lower bound used for gear-selection logic (avoid lugging)

% --- Launch / standing-start model (added 2026-09-23, gap 3 of the ---
% --- 5-item completeness menu, for rule D.9 Acceleration) ---
% RPM held via clutch slip during a standing-start launch, BEFORE the
% car's wheel speed "catches up" to what 1st gear implies at this RPM --
% see driveline/wheel_force_at_speed.m's launch-phase branch for the full
% physics. Ideally set near your engine's PEAK RESTRICTED TORQUE rpm
% (wheel torque in a fixed gear is just engine torque x gear ratio, so
% peak engine torque = peak launch thrust), balanced against realistic
% clutch-slip control. Clutch TORQUE CAPACITY itself (whether the clutch
% can hold this RPM without additional slip-related losses) is NOT
% modeled -- assumed sufficient. MUST be > ep.min_usable_rpm for the
% launch-phase/normal-gear-search transition to be continuous (no torque
% discontinuity at the handoff speed) -- build_vehicle.m warns if this
% invariant is violated. 9500 rpm is a placeholder pending a real
% restricted-torque-curve peak (see engine_torque_restricted.m).
ep.launch_rpm        = 9500;

ep.fuel              = 'gasoline';         % 'gasoline' or 'E85'
ep.restrictor_d_mm   = 20.0;               % IC.2.4.3.a (use 19.0 for E85, IC.2.4.3.b)

% --- Restrictor / breathing model (REBUILT 2026-09-24, see below) ---
% Rules IC.2.4.1 (single circular restrictor, all airflow through it),
% IC.2.4.2.a (NA sequence: throttle body -> restrictor -> engine),
% IC.2.4.3.a/.b (max diameter 20.0 mm gasoline / 19.0 mm E85), IC.2.4.5
% (the restricting cross-section must not be movable/flexible -- this
% model already assumes a single fixed-geometry throat, so nothing to
% add there).
%
% The OLD model (kept below as `restrictor_Cd_eff`/`intake_VE`, reachable
% via `legacy_restrictor_model=true`) used a single lumped "effective Cd"
% and a flat min(1, supply/demand) cutoff -- zero penalty until the
% restrictor chokes, then a sharp corner, and friction/pumping torque
% scaled down along with the airflow (physically backwards -- friction
% doesn't go away when the engine is starved of air). The NEW model
% (default) solves a genuine quasi-steady supply=demand equilibrium for
% the intake manifold pressure at every RPM, which removes both issues.
% See THEORY_AND_DESIGN_GUIDE.md sec.8.1 for the full derivation; see
% engine/restrictor_model.m, engine/engine_friction_torque.m,
% engine/engine_torque_restricted.m for the implementation.
ep.legacy_restrictor_model = false;        % true = reproduce the pre-2026-09-24 model exactly

ep.restrictor_Cd     = 0.97;               % steady-flow venturi discharge coefficient
                                            % (a well-made venturi: 0.95-0.99) -- NOT the
                                            % same thing as the old restrictor_Cd_eff below.
ep.eta_rec           = 0.85;               % diffuser pressure recovery fraction (0-1): how
                                            % much of the throat's dynamic head the diffuser
                                            % recovers back into the manifold. Placeholder --
                                            % depends on the team's own restrictor/diffuser
                                            % geometry, not measurable from a dyno pull alone.
ep.pulse_factor      = 0.92;               % fraction of STEADY-flow restrictor capacity a
                                            % real pulsating 4-cylinder intake can actually
                                            % use (~0.85 small plenum, ~0.95 large plenum).
                                            % Placeholder -- calibrate together with beta.
ep.beta              = 0.86;               % CALIBRATED 28 Sep 2026 (review finding E1): fit_restrictor_params.m
                                           % against the team's digitised restricted dyno pull gives 0.86 (RMS 2.8 N*m,
                                           % valid 4,200-9,600 rpm; extrapolated above). Was 1.0 (uncalibrated).
                                           % breathing factor: the TEAM'S OWN intake +
                                            % exhaust system's air demand relative to the
                                            % stock airbox/exhaust the unrestricted curve
                                            % above was measured with. Below ~9000 rpm the
                                            % restrictor barely matters (see sec.8.1), so
                                            % this is what a low/mid-range RESTRICTED dyno
                                            % pull actually calibrates -- see
                                            % engine/fit_restrictor_params.m. Placeholder
                                            % (1.0 = "breathes exactly like stock") until a
                                            % real restricted pull exists.
ep.isfc_kg_per_kWh   = 0.245;              % indicated specific fuel consumption -- shapes
                                            % how much air the unrestricted curve implies the
                                            % engine is pulling at each RPM. Placeholder,
                                            % typical small high-revving 4-stroke SI value.
ep.afr               = 12.8;               % WOT air-fuel ratio (mass), used the same way.
                                            % Placeholder, typical rich-of-stoich WOT value.

% --- Friction (FMEP-based, added 2026-09-24) ---
% fmep(RPM) = a + b*S_p(RPM) [bar], S_p = mean piston speed = 2*stroke*RPM/60.
% T_fric = fmep*Vd/(4*pi) (same MEP->torque form as the extra pumping-loss
% term in restrictor_model.m). Needed so restrictor de-rating can be
% applied to INDICATED torque only (T_unrestricted + T_fric), not to
% friction itself -- see sec.8.1. Placeholders, typical high-revving
% motorcycle-engine literature values.
ep.friction_fmep_a_bar          = 0.40;
ep.friction_fmep_b_bar_per_mps  = 0.06;
ep.stroke_m                     = 0.0425;  % 42.5 mm, matches the displacement/bore-stroke
                                            % spec above

% --- Legacy restrictor model (kept only for `legacy_restrictor_model=true`) ---
ep.restrictor_Cd_eff = 0.62;               % EFFECTIVE discharge coefficient. Lumped the
                                            % ideal choked-flow Cd (~0.8-0.9 for a smooth
                                            % venturi) together with real losses from
                                            % pulsating (non-steady) reciprocating-engine
                                            % intake flow -- SUPERSEDED by the split
                                            % restrictor_Cd/pulse_factor pair above; kept
                                            % only so legacy_restrictor_model=true can
                                            % reproduce old results exactly.
ep.intake_VE         = 0.90;               % assumed volumetric efficiency at/near WOT --
                                            % SUPERSEDED by the isfc/afr-derived demand
                                            % shape above; kept only for the legacy path.

ep.ambient_P0_Pa     = 101325;             % explicit p0, used consistently by the
                                            % restrictor, demand, and pumping-loss terms
ep.ambient_T0_K      = 298;                % explicit T0, same. Choked flow scales with
                                            % p0/sqrt(T0) -- this is a STATIC-dyno / no-ram-
                                            % air condition, appropriate for an FSAE intake.

% --- Automatic launch_rpm (added 2026-09-24) ---
% When true (default), build_vehicle.m sets veh.engine.launch_rpm to the
% RPM of PEAK RESTRICTED torque, computed AFTER the restrictor model
% above is built, clamped to stay > min_usable_rpm (the sec.8.4
% continuity invariant). Set false to keep the manual ep.launch_rpm value
% below (e.g. once a real clutch-slip strategy or restricted-dyno peak is
% known and you want it fixed rather than auto-tracking).
ep.launch_rpm_auto  = true;

% --- Efficiency-event fuel model ---
ep.BSFC_g_per_kWh    = 400;    % brake specific fuel consumption, g/kWh (typical small
                                % restricted 4-stroke IC engine at part/full load; tune
                                % with a real BSFC map if available)
ep.gasoline_density_kg_per_L = 0.745;
ep.gasoline_CO2_kg_per_L     = 2.31;  % Rule D.13.4.1.a
ep.E85_CO2_kg_per_L          = 1.65;  % Rule D.13.4.1.b

% --- Optional real dyno data override (UNRESTRICTED curve) ---
% If a file 'engine/cbr600rr_dyno.csv' exists with two columns
% [RPM, Torque_Nm] (UNRESTRICTED, i.e. measured with restrictor removed,
% or corrected back to unrestricted), it is used instead of the built-in
% placeholder curve in cbr600rr_torque_unrestricted.m. This curve still
% gets run through the analytical choked-flow restrictor_model.m to
% produce the final restricted torque curve.
ep.dyno_csv_path = fullfile(fileparts(fileparts(mfilename('fullpath'))), ...
                             'engine', 'cbr600rr_dyno.csv');

% --- Optional real dyno data override (RESTRICTED curve) ---
% If a file 'engine/cbr600rr_dyno_restricted.csv' exists with two columns
% [RPM, Torque_Nm] measured WITH the FSAE intake restrictor already
% installed -- the far more common real-world case, since most teams
% dyno the car/engine as it will actually race, restrictor and all --
% engine_torque_restricted.m uses it DIRECTLY as the final at-the-crank
% restricted torque curve, skipping the analytical restrictor model
% entirely (running that model on an already-restricted curve would
% double-restrict it). This takes priority over dyno_csv_path above if
% both files exist, since a real restricted pull is strictly more
% direct/authoritative for the number this whole simulation actually
% needs. See engine_torque_restricted.m and dyno_torque_restricted.m.
ep.dyno_restricted_csv_path = fullfile(fileparts(fileparts(mfilename('fullpath'))), ...
                             'engine', 'cbr600rr_dyno_restricted.csv');

end
