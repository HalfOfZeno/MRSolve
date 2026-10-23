function vp = vehicleParams()
%VEHICLEPARAMS Vehicle-level parameters used by anti-geometry, Ackermann,
%   and (new) roll-stiffness / lateral-load-transfer metrics. NONE of these
%   are present in equations.txt - all PLACEHOLDER, update with real values
%   as the car's design matures (mass properties from a CAD mass rollup,
%   spring/ARB rates from the actual parts you buy or wind, etc.).
vp = struct();

% ---- Geometry: DERIVED from the corner hardpoints (2026-09-24) -----------
% Wheelbase and tracks used to be separate hand-typed placeholders (1535 /
% 1220 / 1180 mm) that did not match the hardpoints this project actually
% solves, so the V.1.2 wheelbase check passed on a number the geometry
% never had (solver code review findings L6/S5). They are now computed from
% the wheel centres in config/frontHardpoints.m / rearHardpoints.m - see
% config/deriveVehicleGeometry.m. The wheel-centre coordinates themselves
% are still PLACEHOLDER (not in equations.txt): shipped data gives
% wheelbase 1520 mm (1517.5 mm from the real ball-joint X alone), which is
% BELOW FSAE Rules 2027 V1.0 V.1.2's 1525 mm minimum - so the rules gate
% now reports that honestly. makeChassisCandidate.m keeps these in step
% with the translated hardpoints.
% CONFIRMED 2026-09-28 (Round 9g): the team stated directly that the real,
% fixed new-chassis dimensions are wheelbase=1535mm, trackFront=1220mm,
% trackRear=1180mm - these are NOT free design variables. Round 9f had
% briefly (and mistakenly) treated wheelbase/track as re-derivable from
% FSAE_LTS's lap-time sweep and moved to 1530/1250/1200mm; that was wrong
% and has been reverted. config/frontHardpoints_NewChassis_v6.m /
% rearHardpoints_NewChassis_v6.m are back on the real 1535/1220/1180
% geometry (identical corner shape to v4/v5 - only vp-level parameters
% below were re-derived against the correct track width).
geo = deriveVehicleGeometry(frontHardpoints(), rearHardpoints());
vp.wheelbase          = geo.wheelbase;             % mm (derived, see above)
vp.trackFront         = geo.trackFront;            % mm (derived)
vp.trackRear          = geo.trackRear;             % mm (derived)
vp.wheelbaseBallJoint = geo.wheelbaseBallJointMm;  % mm, from real ball-joint X only (reference)
vp.cgHeight            = 260;   % DESIGN TARGET, mm (sprung+unsprung combined CG height).
                                 % Lap time is monotonic in CG height on this chassis (~313ms per
                                 % 10mm, FSAE_LTS autocross sweep) - no interior optimum exists, only
                                 % 'as low as chassis packaging allows'. 260mm is a documented AIM,
                                 % not a measured value. It DOES now have a real upper bound: FSAE
                                 % Rules 2027 V1.0 IN.11.2.2's 60-degree tilt test (no roll at 60 deg
                                 % from horizontal, ~1.7g) implies, via a simple rigid-body pivot-
                                 % about-the-downhill-tire-contact model (tan(theta) = (track/2)/hCG,
                                 % ignoring tyre/suspension compliance), a MAXIMUM CG height of
                                 % (narrower track/2)/tan(60deg) = 590mm/1.732 = 340.6mm at this
                                 % chassis's REAL, FIXED 1180mm rear track (the narrower axle governs;
                                 % corrected 2026-09-28, Round 9g - Round 9f had briefly, mistakenly
                                 % re-derived the track to 1200mm rear before the team confirmed
                                 % 1220F/1180R are the actual fixed dimensions) - 260mm is comfortably
                                 % inside that ceiling, so CG height is currently bounded by
                                 % packaging, not by this rule. Update to the real measured value the
                                 % moment a CAD mass rollup exists.
vp.frontWeightFraction = 0.45;  % DESIGN TARGET, fraction of total weight on the front axle.
                                 % CORRECTED 2026-09-28 (Round 9g): the team confirmed the real,
                                 % fixed chassis dimensions are 1535/1220/1180 (not Round 9f's
                                 % mistaken 1530/1250/1200 re-derivation), so this reverts to 0.45 -
                                 % the Round 9e sweep result for these actual dims. Round 9f's 0.46
                                 % was a real finding, but for the wrong track width; it does not
                                 % apply here.
vp.frontBrakeBias      = 0.65;  % DESIGN TARGET, fraction of brake force at front.
                                 % Re-checked 2026-09-28 (Round 9f, at the mistaken WB1530/1250/1200
                                 % dims): raw LTS optimum moved only slightly (0.74 -> 0.73), and the
                                 % 1220/1180 dims confirmed real in Round 9g move it negligibly
                                 % further - not worth a third sweep. 0.65 stands as a deliberately
                                 % conservative step toward the ~0.73-0.74 raw optimum, not the raw
                                 % result: lap_sim.m is quasi-steady-state and has no yaw/stability
                                 % penalty for trail-braking rear lock, which is exactly the
                                 % real-world risk a very front-biased brake setup runs into on
                                 % corner entry - a model blind spot, not a false result, but one
                                 % worth a margin for. Originally 0.62 (uninformed placeholder).
vp.rearDriveBias       = 1.00;  % PLACEHOLDER, fraction of drive force at rear (1 = RWD)
% Where brake/drive torque is reacted - sets the reference point of the
% anti-geometry construction (metrics/computeAntiGeometry.m): OUTBOARD
% (upright-mounted caliper, e.g. the Wilwood GP200) -> line from the contact
% patch; INBOARD (chassis-mounted diff/brake, torque through halfshafts) ->
% line from the wheel centre.
vp.frontBrakesInboard  = false; % Wilwood GP200 calipers on the uprights
vp.rearBrakesInboard   = false; % PLACEHOLDER (T.3.1.5 would also allow one brake on the LSD)
vp.rearDriveInboard    = true;  % chain-driven diff on the chassis, halfshafts to the uprights

% ---- Mass properties (NEW - for roll stiffness / load transfer) -----------
% Split into sprung/unsprung because only the SPRUNG mass's CG height above
% the roll axis drives the "elastic" (spring-resisted) load transfer term;
% the "geometric" (roll-centre) term uses the SPRUNG axle weight and the
% unsprung masses get their own term at their own CG height - see
% metrics/computeLoadTransfer.m for exactly how these are used, and the
% theory report (docs/THEORY_AND_CODE_GUIDE.md) for the derivation.
vp.totalMass             = 300;  % DESIGN TARGET, kg (car + driver). Updated 2026-09-28
                                  % (Round 9f): reconciled with the separate FSAE_LTS project's
                                  % OWN, previously un-reconciled mass placeholder (mass_car=230
                                  % + mass_driver=75=305kg) - these two projects had been
                                  % carrying different mass guesses since Round 7 and nobody had
                                  % noticed. 300kg splits the difference against this project's
                                  % old 290kg; FSAE_LTS's mass_car should be updated to 225kg to
                                  % match (225+75=300) the next time that project is touched.
vp.unsprungMassPerCorner = 9;    % PLACEHOLDER, kg (upright+wheel+tyre+brake+ hub +
                                  %   the suspension-arm share that moves with the
                                  %   wheel; a common FSAE rule-of-thumb estimate)
vp.unsprungCgHeightMm    = 228.6; % PLACEHOLDER, mm - unsprung-mass CG height, taken as
                                  %   the loaded tyre radius (used by the unsprung term
                                  %   of metrics/computeLoadTransfer.m, added 2026-09-24)
vp.tireVerticalRate      = 140;   % PLACEHOLDER, N/mm - tyre vertical (radial) rate, in
                                  %   series with the wheel rate for ride frequency
                                  %   (FSAE slicks ~110-180 N/mm at race pressure)

% ---- Spring / anti-roll-bar rates -------------------------------------------
% Wheel-rate at the WHEEL is springRate * installRatio(travel), where
% installRatio = motionRatio^2 is already computed by computeMotionRatios.m
% from the pushrod/bellcrank geometry - these are the coil-over spring rates
% themselves (measured along the damper axis), not wheel rates.
%
% REAL catalog values - CORRECTED 2026-09-27 (team confirmed: Ohlins only,
% not Cane Creek). The Round 6 (2026-09-22) version of this block sourced
% these rates from db_springs.pdf, a Cane Creek DBB2.25 catalog - but that
% spring family was never actually confirmed as fitted, and the Ohlins
% TTX25 MkII FSAE has its own spring range/family (sold via the usual FSAE
% resellers - e.g. 3DM/KAZ - rather than badged "Ohlins" on the coil
% itself, but this is what "Ohlins" means here: the range paired with and
% sold for THIS damper, not Cane Creek's DBB2.25). Range: 150-650 lb/in
% (26.3-113.8 N/mm), confirmed both from Ohlins' own product page
% (ohlins.eu/en/products/automotive/ttx25-mkii-fsae-200--6682, 13 steps)
% and independently from a reseller's spring listing for this exact damper
% (3dmmotorsport.com/products/09-03-fsxxx, matching step pattern for the
% lower half of the range). 250 and 300 lb/in - the same lb/in figures
% chosen in Round 6 - are BOTH real steps in this catalog too, so the
% N/mm values below are UNCHANGED; only the source/part citation is
% corrected. Still NOT yet a ride-frequency-target-driven selection -
% revisit once Section 2 of runDesignAnalysis.m's ride frequency output is
% used to actually tune this.
%   Full Ohlins TTX25 MkII FSAE spring range (lb/in -> N/mm): 150->26.3,
%   175->30.6, 200->35.0, 225->39.4, 250->43.8, 300->52.5, 350->61.3,
%   400->70.1, 450->78.8, 500->87.6, 550->96.3, 600->105.1, 650->113.8.
%   (SUPERSEDED, kept for history only: the Cane Creek DBB2.25 catalog
%   previously cited here - 250->43.8, 300->52.5, 350->61.3, 400->70.1,
%   450->78.8, 500->87.6, 550->96.3, 600->105.1, 650->113.8, 700->122.6,
%   750->131.3 - is a different, NOT-Ohlins spring family and should not
%   be used for ordering parts.)
vp.springRateFront = 26.3;   % N/mm - Ohlins TTX25 MkII FSAE spring, 150 lb/in.
                              % DERIVED 2026-09-28 (Round 9f, re-confirmed Round 9g at the corrected
                              % 0.45 front weight fraction) from a target ride frequency (2.5 Hz
                              % front, standard FSAE range, not itself derivable without a track-
                              % roughness/ride model - flagged as a heuristic INPUT to this
                              % derivation) via f = sqrt(k_wheel/m_sprung_corner)/(2*pi), using this
                              % chassis's front sprung corner mass (58.5kg) and the solved front
                              % motion ratio. The exact solved rate (~22.3 N/mm) falls BELOW the
                              % Ohlins catalog's softest step (150lb/in=26.3N/mm) - rounded UP to the
                              % softest available part, giving an actual ride frequency of ~2.71Hz
                              % (slightly stiffer than the 2.5Hz aim, since a softer spring isn't
                              % orderable). Was 250lb/in/43.8N/mm (an uninformed catalog pick).
                              % Spring rate itself does not depend on track width, so Round 9g's
                              % wheelbase/track correction left this value unchanged.
vp.springRateRear  = 52.5;   % N/mm - Ohlins TTX25 MkII FSAE spring, 300 lb/in.
                              % Re-derived the same way (2026-09-28, Round 9f, re-confirmed Round 9g),
                              % target 2.8Hz rear (standard ~10-15% stiffer than front for a RWD FSAE
                              % car), rear sprung corner mass 73.5kg. The solved rate (~52.6 N/mm)
                              % landed almost exactly on this catalog step - coincidentally UNCHANGED
                              % from the old uninformed guess, but now for a derived reason: actual
                              % frequency ~2.80Hz, right at the aim. Track-independent, so unaffected
                              % by Round 9g's wheelbase/track correction.
% Anti-roll bar roll-stiffness contribution, expressed directly in torque
% per degree of chassis roll (bar geometry - blade length, arm length, tube
% OD/ID/material - is not modelled here; if/when it is, replace these two
% numbers with a proper bar-stiffness calc). Zero = no ARB fitted.
vp.arbStiffnessFront = 130.0;  % N*m/deg - DERIVED 2026-09-28 (Round 9g, recomputed
                                % against the REAL fixed 1220mm front / 1180mm rear track - Round 9f's
                                % 130.6 was computed against a mistaken 1250/1200mm track and has been
                                % superseded; the correction moved this by <1%). With ride-frequency-
                                % set springs alone, pure-spring front roll-stiffness share is only
                                % ~44.5% against the FSAE_LTS-derived 54-58% lap-time-optimal target -
                                % closing that gap by stiffening the front SPRING would blow past the
                                % 2.5Hz ride-frequency target, so a front ARB (which adds roll
                                % stiffness without adding single-wheel bump rate - the textbook
                                % reason ARBs exist) is the mathematically correct tool. 130.0 Nm/deg
                                % of added front roll stiffness closes the gap exactly to 56.0% (the
                                % target band's centre), computed via metrics/computeRollStiffness.m's
                                % own Kphi_springs + Kphi_ARB model at the correct track width. Bar
                                % geometry (blade/arm length, tube OD/ID/material) to realize this
                                % rate is not modelled - a real ARB design pass would need to hit this
                                % Nm/deg target, not just this number appearing in code.
vp.arbStiffnessRear  = 0;  % No rear ARB needed - springs alone give the rear axle more than
                            % enough share once the front gets its ARB; adding one would only
                            % overcorrect away from the 56% target. Genuinely 0 by derivation, not
                            % an unset placeholder.

% ---- Reference condition for the load-transfer example (NEW) --------------
% Not a lap simulation - just "how much load transfers at this one lateral
% acceleration", a standard first-pass number every FSAE team computes by
% hand early on. 1.5g is a typical achievable skidpad figure for a modern
% FSAE car on slicks; change it to whatever condition you want to check.
vp.exampleLatAccelG = 1.5;  % PLACEHOLDER, g

% ---- Damper: Ohlins TTX25 MkII (2015) --------------------------------------
% Confirmed 2026-09-22 from the team's own datasheets: FSAE_Schematic_2014.pdf
% (a Cane Creek TTX-25 cutaway - Ohlins' TTX line uses this same twin-tube,
% remote-reservoir architecture) and _TTX25_MkII_Dyno_N_vs_mmps.pdf (the
% actual Ohlins dyno force-vs-velocity sheet). Twin-tube with a separate gas
% reservoir (nitrogen, isolated by a dividing piston), and genuinely 4-WAY
% independently adjustable - four separate poppet/needle valves (low- and
% high-speed circuits, each split for compression AND rebound), not a single
% shared bleed. TTX25 MkII units delivered to FSAE/QM customers carry the
% "C12/R12" internal shim-stack (valving) spec - see
% metrics/computeDamperForce.m for the force-vs-velocity model built from
% that sheet's C12/R12 page, and its header for exactly how it was
% calibrated (and its honest error bars - it is a hand-read approximation of
% a printed chart, not digitized raw dyno data).
vp.damperModel     = 'Ohlins TTX25 MkII (2015)';
vp.damperValveSpec = 'C12/R12 (factory FSAE/QM delivery spec)';
% Real valve-spec options the TTX25 MkII dyno sheet documents (six shim-
% stacks; C12/R12 above is the one FSAE/QM units actually ship with) -
% recorded for reference only. Source: _TTX25_MkII_Dyno_N_vs_mmps.pdf
% (kaztechnologies.com), added 2026-09-27.
vp.damperValveSpecOptions = {'C11/R11','C12/R12','C13/R13','C21/R21','C22/R22','C23/R23'};

% Real, physical adjuster detent positions (added 2026-09-27, same dyno
% sheet) - the actual clicks/turns the sheet was swept at, not just the
% 0/max endpoints already used as the softening range in
% metrics/computeDamperForce.m. LS adjuster uses a 3mm hex, counted in
% clicks from fully closed (stiffest); HS adjuster uses a 12mm hex,
% counted in turns from fully open (softest).
% vp.damperLSClicksFromClosed/vp.damperHSTurnsFromOpen below should be one
% of these values - computeDamperForce.m warns if they aren't a real
% detent.
vp.damperLSClickOptions = [0 2 4 6 10 15 25];   % clicks from fully closed
vp.damperHSTurnOptions  = [0 1 2 3 4.3];        % turns from fully open

vp.damperLSClicksFromClosed = 10;  % ASSUMED-DAMPER: external low-speed
                                    % adjuster position (0 = fully closed/
                                    % stiffest, higher clicks = softer). A
                                    % reasonable mid-range starting point,
                                    % NOT measured off a physical damper -
                                    % update once the team sets a real
                                    % baseline setting.
vp.damperHSTurnsFromOpen    = 2;   % ASSUMED-DAMPER: external high-speed
                                    % adjuster position (0 = fully open/
                                    % softest, ~4.3 turns = fully closed/
                                    % stiffest, per the dyno sheet's own
                                    % adjuster-range notation).

% Real Ohlins TTX25 MkII FSAE physical spec (added 2026-09-27, from Ohlins'
% own product page, ohlins.eu/en/products/automotive/
% ttx-25-mkii-fsae-200--6682) - not previously in this file. Useful for
% mount/bracket clearance and packaging; separate from the stroke/length
% numbers already used to correct vp.shockStrokeMax just below.
vp.damperLengthExtendedMm   = 200;  % mm, eye-to-eye, fully extended (same "200/57" part number that corrected vp.shockStrokeMax below)
vp.damperLengthCompressedMm = 143;  % mm, eye-to-eye, fully compressed (200 - 57mm stroke; not independently measured, see vp.shockStrokeMax's own note)
vp.damperWeightG            = 394;  % g, damper only, WITHOUT spring
vp.damperBearingIdMm        = 8;    % mm, spherical bearing (rod-end) inner diameter, both eyes
vp.damperBearingWidthMm     = 8;    % mm, spherical bearing ball width, both eyes
vp.damperBearingOdMm        = 15;   % mm, spherical bearing outer diameter, both eyes

vp.shockStrokeMax = 57;   % mm - CORRECTED 2026-09-27. This is the Ohlins TTX25
                          % MkII FSAE's own stroke, from its "200/57" part
                          % number (P/N GTTX25): 200mm extended eye-to-eye,
                          % 57mm stroke, ~143mm compressed (200-57, itself
                          % not directly measured - confirm against Ohlins
                          % drawing DB-FSAE-Outer_Dims1.pdf at
                          % kaztechnologies.com). Source: Ohlins' own product
                          % page, ohlins.eu/en/products/automotive/
                          % ttx-25-mkii-fsae-200--6682. The PREVIOUS value
                          % here (57.15mm / 2.25in) was actually the Cane
                          % Creek DBB2.25 spring's travel spec, not the
                          % Ohlins damper's own stroke - close by
                          % coincidence, but the wrong source; see the
                          % spring-rate note above. Replaces the earlier
                          % ~50mm estimate (2026-09-22), corrected again here
                          % once the actual Ohlins datasheet was found.
% Where the damper sits in its stroke at ride height (driver seated) and
% the wheel-travel window the suspension is designed for - both needed to
% turn "stroke" into "usable wheel travel" for FSAE Rules 2027 V1.0 V.3.1.1
% (>= 50 mm usable travel with a driver seated). Added 2026-09-24 (solver
% code review findings S5/S8), see metrics/computeShockStrokeUsage.m.
vp.shockRideHeightCompressionFrac = 0.35;  % PLACEHOLDER: fraction of stroke already
                                           %   compressed at ride height (0.35 -> 65%
                                           %   of the stroke left for bump)
vp.designWheelTravelMm = [-25 25];         % PLACEHOLDER [droop bump] design window, mm

% Representative wheel velocity for the illustrative peak-damper-force
% check in Section 2 of runDesignAnalysis.m (metrics/computeDamperForce.m) -
% same spirit as vp.exampleLatAccelG above: not a real time-domain/road-
% input simulation (this project has none), just "how much force does the
% damper see at this one representative wheel-center velocity". 150 mm/s is
% a moderate-severity bump/curb-strike wheel velocity, well inside the
% dyno sheet's own 0-255mm/s tested range.
vp.exampleWheelVelocityMmPerS = 150;  % PLACEHOLDER-ish, see note above

% Real digitized dyno data override (NEW 2026-09-22, opt-in, empty by
% default): if this points to a real CSV file (schema documented in
% metrics/loadDamperDynoCurve.m's header - velocity_mmps,
% force_compression_N, force_rebound_N columns), metrics/computeDamperForce.m
% uses it directly instead of the bilinear approximation above. Mirrors the
% ep.dyno_restricted_csv_path pattern already used in the separate
% FSAE_LTS project for the same class of problem (a real-data hook that
% sits empty until the team supplies the file). Get real data either from
% Ohlins' own dyno software raw export (their software typically produces
% one alongside the PDF plot the team already has), or by digitizing
% _TTX25_MkII_Dyno_N_vs_mmps.pdf's C12/R12 curve with a tool like
% WebPlotDigitizer.
vp.damperDynoDataPath = '';   % PLACEHOLDER (empty = not set)

% ---- Tyre (NEW 2026-09-22, ASSUMED-TIRE-1) ---------------------------------
% No real tyre data exists for this car - FSAE TTC (Tire Test Consortium)
% data is NDA'd/de-identified, the same constraint the separate FSAE_LTS
% lap-time project documents for its own tire model. This single assumed
% peak LATERAL friction coefficient exists only to drive the
% elastokinematic compliance correction (metrics/estimateCornerLateralForce.m,
% core/complianceStub.m) with SOME force number - it is not a real
% load-sensitive tyre model. 1.4 is a representative peak lateral mu for
% a modern FSAE slick (typical published range ~1.2-1.8 depending on
% compound/temperature) - a rough order-of-magnitude placeholder, not a
% specific tyre's measured value.
vp.tireMuyAssumed = 1.4;   % PLACEHOLDER, ASSUMED-TIRE-1, dimensionless

% ---- Driveshaft / CV joint (NEW, RWD only) ---------------------------------
vp.cvMaxAngleDeg = 22;      % PLACEHOLDER, deg (typical working-angle rating
                             % for a common FSAE plunging/fixed CV joint -
                             % check your actual joint's spec sheet; tripod
                             % joints often tolerate more, some fixed
                             % Rzeppa-style joints less)

% ---- Steering rack (NEW 2026-09-23) -----------------------------------------
% The team has identified the actual part: a Narrco 15T (15-tooth pinion)
% rack-and-pinion unit. Its physical rack travel/length is UNCONFIRMED as
% of 2026-09-23 - vp.steeringRackTravelMm below is still the same
% PLACEHOLDER +-40mm half-width core/runLateralGSweep.m's rack->steer
% lookup has used since Round 7 (ASSUMED-STEER-2), just now a NAMED
% parameter instead of a bare literal, so replacing it with the real
% travel once measured/specced is a one-line change here rather than a
% code edit in runLateralGSweep.m. The 15T pinion tooth count itself sets
% the STEERING RATIO (rack mm per pinion/steering-wheel degree) via the
% rack's pitch diameter, which is what ASSUMED-STEER-1's illustrative
% target-steer-angle-vs-lateral-g law is still standing in for - knowing
% the rack model is a step toward replacing that law with a real one, but
% is not sufficient by itself (the pitch diameter/pinion spec would also
% be needed). See docs/THEORY_AND_CODE_GUIDE.md Round 8 section.
vp.steerOuterDegPerG     = 25 / 1.5;       % PLACEHOLDER, ASSUMED-STEER-1, deg of OUTER-wheel steer per
                                            % g of lateral acceleration (the whole-car sweep's target
                                            % steer law; was "25 deg at the sweep's own max |ay|", which
                                            % made the steer at a given g depend on the sweep range)
vp.steeringRackModel     = 'Narrco 15T';   % identified 2026-09-23
vp.steeringRackTravelMm  = 80;             % PLACEHOLDER, ASSUMED-STEER-2,
                                            % mm, full travel (+-40mm) -
                                            % UNCONFIRMED, update the moment
                                            % the team measures/specs it

% ---- Chassis structure envelope (NEW 2026-09-23, Round 8) ------------------
% Used only by metrics/computeChassisPackaging.m to flag suspension
% hardpoints that would sit inside the Side Impact Structure's rule-
% mandated zone - a first-pass "will the chassis and suspension designs
% collide" screen for a NEW chassis, not a rules-compliance check (see
% that function's header for exactly why). The HEIGHT band below is a REAL
% rule number (FSAE Rules 2027 V1.0, F.6.4.4.b for a tube-frame Upper Side
% Impact Member / F.7.5.1-3 for a monocoque-equivalent zone: top edge/zone
% must lie 290-345mm above the lowest point of the Lower Side Impact
% Structure or floor). Where the Front Hoop and Main Hoop actually sit
% longitudinally, and how far outboard the side structure sits, are
% PLACEHOLDERS (ASSUMED-CHASSIS-1/2/3) because no chassis CAD exists yet
% for this new chassis - exactly what this tool is being used to help
% design. Update these three as soon as a rough chassis layout exists.
vp.chassisFrontHoopX     = 50;    % PLACEHOLDER, ASSUMED-CHASSIS-1, mm -
                                   % near the front axle
vp.chassisMainHoopX      = 1350;  % PLACEHOLDER, ASSUMED-CHASSIS-2, mm -
                                   % ahead of the rear axle, behind the
                                   % driver's shoulders
vp.chassisSideHalfWidth  = 280;   % PLACEHOLDER, ASSUMED-CHASSIS-3, mm -
                                   % half-width (from centerline) of the
                                   % chassis side structure/SIS
vp.chassisSideWallDepthMm = 40;   % PLACEHOLDER, mm - depth of the side structure (SIS tubes /
                                  %   monocoque side) inboard of chassisSideHalfWidth, for the
                                  %   keep-out screen's zonePart label
vp.chassisLowerSISHeightMm = 75;  % PLACEHOLDER, ASSUMED-CHASSIS-4, mm - height of
                                   % the lowest point of the Lower Side Impact
                                   % member above ground. V.1.4.2: must be <= 90 mm,
                                   % should be <= 75 mm. F.6.4.4.b measures the
                                   % 290-345 mm upper-member band FROM this point,
                                   % not from the ground (added 2026-09-24).
end
