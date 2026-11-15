function car = carDefault()
%CARDEFAULT The ONE vehicle definition of MRSolve (formerly FSAE_SimSuite); cars are specs on top of it
% (car/specs/*.m via car/buildCar.m).
%
%   car = carDefault()
%
% Every solver in the suite reads from this struct (directly, or through the
% two legacy views carToVp.m -> kinematics code and build_vehicle.m/
% carVehicleParams.m -> lap-sim code). Numbers live HERE and nowhere else;
% the old FSAE_Suspension_Sim config/vehicleParams.m and FSAE_LTS
% vehicle/vehicle_params_default.m are now thin adapters over this file.
%
% Every parameter carries a source tag in carRegistry.m:
%   REAL        measured / vendor / CAD data
%   DERIVED     computed from other inputs (hardpoints, rules, formulas)
%   TARGET      a design aim the team set (e.g. CG height)
%   PLACEHOLDER a representative guess that must be replaced before a
%               number is trusted for a design decision
% The reconciliation of the two projects' previously-different values is
% recorded in docs/CHANGELOG.md (28 Sep 2026) and claude/FSAE_SimSuite_plan.md (historical file name).
%
% Units: SI in this struct (m, kg, N, deg, Hz) EXCEPT where the suffix says
% otherwise (_mm, _Npmm = N/mm, _NmPerDeg). Hardpoints stay in mm (the
% kinematics solver's native unit, origin = front-axle midpoint on the
% ground, X rearward, Y to the left, Z up).

car = struct();
car.meta = struct('name', 'FSAE 2027 car - v6 hardpoints', ...
                  'suiteVersion', '1.0.0-phase1', ...
                  'hardpointSet', 'NewChassis_v6 (Round 9g, 28 Sep 2026)');
car.model = 'qss';        % 'qss' (quasi-steady-state, default) | 'transient' (Phase 2)

%% Geometry ---------------------------------------------------------------
car.geometry.hpFront = frontHardpoints();          % left-front corner, mm
car.geometry.hpRear  = rearHardpoints();           % left-rear corner, mm
geo = deriveVehicleGeometry(car.geometry.hpFront, car.geometry.hpRear);
car.geometry.wheelbase_m           = geo.wheelbase  / 1000;   % DERIVED from wheel centres (1.535, team-confirmed)
car.geometry.trackFront_m          = geo.trackFront / 1000;   % DERIVED (1.220)
car.geometry.trackRear_m           = geo.trackRear  / 1000;   % DERIVED (1.180)
car.geometry.wheelbaseBallJoint_mm = geo.wheelbaseBallJointMm;
car.geometry.wheelRadius_m         = 0.2286;   % PLACEHOLDER - 18 in OD / 10 in wheel class; team to confirm tyre
car.geometry.tireSectionWidth_m    = 0.190;    % PLACEHOLDER
car.geometry.overallWidthAllowance_m = car.geometry.tireSectionWidth_m + 0.02;
car.geometry.overallWidth_m = max(car.geometry.trackFront_m, car.geometry.trackRear_m) ...
                              + car.geometry.overallWidthAllowance_m;   % DERIVED (bodywork envelope proxy)

%% Mass properties --------------------------------------------------------
car.mass.car_kg     = 225;    % TARGET (300 kg total reconciled 28 Sep 2026; was 230 in LTS)
car.mass.driver_kg  = 75;     % PLACEHOLDER
car.mass.total_kg   = car.mass.car_kg + car.mass.driver_kg;
car.mass.frontFraction = 0.45;  % TARGET (Round 9e/9g lap-time sweep optimum at 1535/1220/1180)
car.mass.cgHeight_m    = 0.260; % TARGET (lap time monotonic in h_cg; ceiling 0.3406 m from IN.11.2.2 tilt test)
car.mass.unsprungPerCorner_kg = 9;       % PLACEHOLDER
car.mass.unsprungCgHeight_m   = 0.2286;  % PLACEHOLDER (~ wheel centre)
car.mass.Izz_kgm2 = 110;   % PLACEHOLDER yaw inertia (typical FSAE 80-130) - consumed by the transient model
car.mass.Ixx_kgm2 = 35;    % PLACEHOLDER roll inertia about the roll axis (sprung mass)
car.mass.Iyy_kgm2 = 100;   % PLACEHOLDER pitch inertia (sprung mass)
car.mass.wheelInertia_kgm2 = 0.20;   % PLACEHOLDER per wheel assembly (typical 0.15-0.35)
% 14 Oct 2026 - the mass model: a component table (mass/massComponents.m,
% PLACEHOLDER masses and positions tuned to the targets above) from which
% carRederiveTotals DERIVES car_kg, frontFraction, cgHeight_m, the three
% inertias, the unsprung mass and CG height and the wheel inertia while
% useComponents is true. Editing one of those scalars directly (a sweep, an
% optimizer, the app table) switches the component model off for that car
% so the edit wins - edit the table to keep the model live.
car.mass.components    = massComponents();
car.mass.useComponents = true;

%% Setup (what the team adjusts at the track) -----------------------------
car.setup.springRateFront_Npmm = 43.8;   % lightest purchasable spring (DBB2.25/250, db_springs.pdf); 2.5 Hz is set by the motion ratio
car.setup.springRateRear_Npmm  = 52.5;   % DERIVED from 2.8 Hz target, Ohlins 300 lb/in step
car.setup.arbFront_NmPerDeg    = 130.0;  % DERIVED - closes the roll-stiffness gap to the 54-58 % front target
car.setup.arbRear_NmPerDeg     = 0;      % DERIVED - not needed (rear springs already give the rear share)
% 14 Oct 2026 - anti-roll bar hardware for the setup sheet (report/setupSheet.m):
% a solid steel U-bar; K_roll = G J / L (track x MR / arm)^2, MR = drop-link travel per wheel travel
car.setup.arbArm_mm        = 100;   % PLACEHOLDER lever arm length
car.setup.arbBarLength_mm  = 500;   % PLACEHOLDER torsion length of the bar
car.setup.arbMotionRatio   = 1.0;   % PLACEHOLDER drop-link travel per wheel travel
car.setup.staticCamberFront_deg = -1.5;  % DERIVED (roll-compensated, -1 deg dynamic target; SAE sign, negative = top in)
car.setup.staticCamberRear_deg  = -1.5;  % DERIVED
car.setup.staticToeFront_deg    = 0;     % PLACEHOLDER per wheel, toe-out positive (no consumer until Phase 2)
car.setup.staticToeRear_deg     = 0;     % PLACEHOLDER
car.setup.brakeBiasFront        = 0.65;  % TARGET (conservative vs the 0.73-0.74 raw QSS optimum, T.3.1.2.c margin)
car.setup.rideHeightCompressionFrac = 0.35;   % PLACEHOLDER fraction of damper stroke used at ride height
car.setup.designWheelTravel_mm  = [-25 25];   % PLACEHOLDER [droop bump] design window
% Damper: Ohlins TTX25 MkII FSAE 200/57 (P/N GTTX25) - REAL vendor data
car.setup.damper.model            = 'Ohlins TTX25 MkII (2015)';
car.setup.damper.valveSpec        = 'C12/R12 (factory FSAE/QM delivery spec)';
car.setup.damper.valveSpecOptions = {'C11/R11','C12/R12','C13/R13','C21/R21','C22/R22','C23/R23'};
car.setup.damper.LSClickOptions   = [0 2 4 6 10 15 25];   % real detents, clicks from fully closed
car.setup.damper.HSTurnOptions    = [0 1 2 3 4.3];        % real detents, turns from fully open
car.setup.damper.LSClicksFromClosed = 10;   % setting (real detent)
car.setup.damper.HSTurnsFromOpen    = 2;    % setting (real detent)
car.setup.damper.stroke_mm            = 57;    % REAL
car.setup.damper.lengthExtended_mm    = 200;   % REAL
car.setup.damper.lengthCompressed_mm  = 143;   % REAL
car.setup.damper.weight_g             = 394;   % REAL
car.setup.damper.bearingId_mm         = 8;     % REAL
car.setup.damper.bearingWidth_mm      = 8;     % REAL
car.setup.damper.bearingOd_mm         = 15;    % REAL
car.setup.damper.dynoDataPath         = '';    % optional digitized dyno CSV (metrics/loadDamperDynoCurve.m)
car.setup.springCatalog_lbin = [250 300 350 400 450 500 550 600 650 700 750];  % REAL (MR005 spec audit, 4 Nov 2026): db_springs.pdf, Cane Creek DBB2.25/xxx - 2.25 in travel, ID 36.3 mm, rate +-5 % (was a 150-650 list: 150-225 do not exist)

%% Tires ------------------------------------------------------------------
car.tires = tire_params_prior();          % PRIOR (24 Oct 2026): Hoosier-class slick on asphalt with an explicit uncertainty box (tp.unc) - NOT team TTC data; see tires/tire_params_prior.m, sweep/tyreRobustness.m
car.tires.muyAssumed        = 1.4;       % PLACEHOLDER peak lateral mu used by the kinematics compliance estimate
car.tires.verticalRate_Npmm = 140;       % PLACEHOLDER tyre radial rate (in series with the wheel rate)
car.tires.rollingResistanceCoeff = 0.015; % PLACEHOLDER
% tyre thermal model (transient solver only; Phase 3, 2026-10-04). OFF by
% default: switch on to see cold-tyre laps and temperature build-up. Every
% number is a PLACEHOLDER until the team has tyre temperature data.
car.tires.thermal = struct('enabled', false, 'heatCapacity_JpK', 2500, 'convection0_WpK', 15, ...
    'convectionPerSpeed_WpKpmps', 3, 'ambient_C', 25, 'initial_C', 25, 'optimum_C', 75, 'width_C', 40, 'gripLoss', 0.2);

%% Aero -------------------------------------------------------------------
car.aero = aero_params_default();        % PLACEHOLDER CL*A / CD*A / CoP

%% Powertrain -------------------------------------------------------------
car.powertrain.engine    = engine_params_default();    % REAL dyno curve, PLACEHOLDER breathing params (beta calibrated 0.86)
car.powertrain.driveline = driveline_params_default(); % REAL gearbox, PLACEHOLDER final drive / TBR
% 14 Oct 2026 - the chain final drive as hardware (powertrain/drivelineSpec.m, optimizeDriveline.m)
car.powertrain.driveline.frontSprocketTeeth  = 13;      % PLACEHOLDER
car.powertrain.driveline.rearSprocketTeeth   = 52;      % PLACEHOLDER (52 / 13 = 4.00 = final_drive)
car.powertrain.driveline.chainPitch_mm       = 15.875;  % REAL 520 chain
car.powertrain.driveline.chainCentreTarget_mm = 400;    % PLACEHOLDER output shaft to axle
car.powertrain.driveLayout    = 'RWD';
car.powertrain.rearDriveBias  = 1.0;     % fraction of drive at the rear (1 = RWD)
car.powertrain.rearDriveInboard = true;  % chain-driven diff on the chassis, halfshafts to the uprights

%% Brakes -----------------------------------------------------------------
car.brakes.caliper            = 'Wilwood GP200 (vehicle/wilwood_gp200_caliper.m)';  % REAL
car.brakes.pedalForceMax_N    = 668;    % PLACEHOLDER (~150 lbf)
car.brakes.pedalRatio         = 5.0;    % PLACEHOLDER
car.brakes.MCBore_in          = 0.700;  % PLACEHOLDER
car.brakes.padMu              = 0.45;   % PLACEHOLDER
car.brakes.rotorDiam_in       = 10.00;  % PLACEHOLDER
car.brakes.rotorEffRadiusFrac = 0.872;  % fl255 (MR005 spec audit): 4908 pad flush with the disc OD, ~1.28 in friction band -> r_eff = R_o - 0.64 in (10 in disc; 0.84 on 8 in)
car.brakes.MCLayout           = 'balance_bar';   % T.3.1.3 two circuits: 'balance_bar' | 'tandem'
car.brakes.balanceBarFront    = [];     % [] = follow brakeBiasFront
car.brakes.frontInboard       = false;
car.brakes.rearInboard        = false;  % PLACEHOLDER (T.3.1.5 would also allow one brake on the LSD)

%% Steering ---------------------------------------------------------------
car.steering.rackModel        = 'Narrco 15T';   % REAL identity
car.steering.rackTravel_mm    = 1.2 * 87.88;    % DECISION 24 Oct 2026: 1.2 handwheel turns lock-to-lock (105.5 mm) - FSAE practice
                                                % sits at 0.9-1.5 turns; Smith (Tune to Win, ch.3) calls ~2 turns / 16:1 the workable
                                                % slowest for a formula car and says faster is better; the 9 m hairpin (D.11.1.1.d)
                                                % needs ~22 deg so 1.2 turns gives an overall ratio ~432/44 = 9.8:1. The ranked
                                                % optimizer sizes the steering arm (tie outer) to reach the hairpin in this travel.
car.steering.steerOuterDegPerG = 25 / 1.5;      % PLACEHOLDER illustrative target outer-wheel steer vs lateral g
% 14 Oct 2026 - the steering system (steering/steeringSystem.m)
car.steering.rackMmPerTurn    = 87.88;          % REAL (Narrco 15T)
car.steering.wheelDiameter_mm = 254;            % PLACEHOLDER handwheel outer diameter (V.3.3.4 near circular)
car.steering.wheelCentre_mm   = [280 0 620];    % PLACEHOLDER handwheel centre, car frame (X rearward from the front axle, Z up); F.5.7.5 keeps it within 250 mm of the front hoop
car.steering.pinion_mm        = [];             % [] = the rack centre (tie-rod inner X / Z on the centreline)
car.steering.efficiency       = 0.85;           % PLACEHOLDER rack + column mechanical efficiency
car.steering.freePlay_deg     = 3;              % PLACEHOLDER declared free play at the handwheel (V.3.2.5 < 7 deg)
car.steering.stiffness_NmPerDeg   = 40;             % PLACEHOLDER torsional stiffness of the steering system about the kingpin (column + rack + tie rod); the Guiggiani 6.18 compliant-steering term (structure/linkCompliance.m)
car.steering.rackXRange_mm        = [-250 250];     % packaging box for the rack centre X given to the ranked optimizer (25 Oct 2026)
car.steering.rackAheadOfFrontHoop = true;       % packaging decision: the rack (tie-rod inner) ahead of the front hoop (ranked optimizer box)

%% Chassis envelope (no chassis CAD yet) ----------------------------------
car.chassis.frontHoopX_mm     = 50;     % PLACEHOLDER
car.chassis.mainHoopX_mm      = 1350;   % PLACEHOLDER
car.chassis.sideHalfWidth_mm  = 280;    % PLACEHOLDER
car.chassis.sideWallDepth_mm  = 40;     % PLACEHOLDER
car.chassis.lowerSISHeight_mm = 75;     % PLACEHOLDER (V.1.4.2: must be <= 90, should be <= 75)
car.chassis.cvMaxAngle_deg    = 22;     % PLACEHOLDER half-shaft CV joint rating
% 24 Oct 2026 - chassis torsional stiffness in series with the axle roll stiffnesses
% (vd/chassisComplianceLLTD.m): carDerive sets derived.LLTD_front from it
car.chassis.torsionalStiffness_NmPerDeg = inf;   % rigid until the team measures the frame; a typical FSAE steel spaceframe is 800-3000 N·m/deg - set e.g. 1200 to see the effect
car.chassis.massPerStiffness_kgPerNmDeg = 0.004; % PLACEHOLDER: the frame mass each N m/deg of torsional stiffness costs (+1000 N m/deg ~ +4 kg of tube; Deakin 2000) - the trade optimizeEverything's 'chassis' stage and marginalReturns price
% chassis envelope and the geometry design limits of the ranked optimizer
% (from the rebuilt FSAE_Suspension_Sim, 29 Sep 2026; adopted 8 Oct 2026)
car.chassis.sisHeight_mm        = 345;      % PLACEHOLDER side-impact structure height band above the lower SIS (F.6.4.4.b / F.7.5.3)
car.chassis.pickupStandoff_mm   = [15 40];  % PLACEHOLDER pickup centre beyond the frame side: bearing clearance to a 25 mm tab + housing
car.design.apexAngleRange_deg   = [50 65];  % wishbone apex angle between the legs at the ball joint
car.design.maxPivotInclination_deg = 15;    % wishbone pivot axis from horizontal in side view (anti-geometry needs a few degrees)
car.design.kingpinLengthMin_mm  = 150;      % ball-joint spacing for upright stiffness
car.design.maxHeaveCamber_deg   = 1.0;      % camber change over 25 mm of heave (guards the camber the lap sim cannot see in braking, bumps and aero)
car.design.minGroundClearance_mm = 25;      % no suspension point closer to the ground over the travel (V.1.4.1 screen)
car.design.rcMigrationTol_mm    = 10;       % ranked target: RMS roll-centre height migration over +-25 mm (25 Oct 2026; 2 mm was never reachable)
car.design.tyreClearance_mm     = 5;        % links to tyre / rim over steer and bump
car.design.travelDesign_mm      = [-30 30]; % droop / bump at the wheel centre the corner is designed over
car.design.rideFreqTarget_Hz    = [2.5 2.8];% front, rear: sets the motion ratio for the lightest catalogue spring
car.design.rollGradientTarget_degPerG = 0.8;% bars sized to this with the points-optimal roll-stiffness split
car.design.rearBumpSteerFirst   = true;     % DECISION 24 Oct 2026: rear toe link designed before the priced camber stages (opt/ranked/rankedTargets.m)
car.geometry.rimRadius_m        = 0.127;    % 10 in wheel (V.4.1 >= 203.2 mm diameter)

%% Suspension structure (14 Oct 2026) -------------------------------------
car.structure = structureDefaults();   % design load factors, safety factor, tube material + catalogue (structure/)
% 24 Oct 2026 - deformation of the suspension itself (structure/linkCompliance.m):
% the toe / camber compliance both solvers use is DERIVED from these
% stiffnesses when model = 'derived' (the optimizer's default); 'manual' uses hp.compliance (rig data),
% 'rigid' zeros it (what a kinematics program shows, not what the car does)
car.structure.compliance = struct('model', 'manual', ...   % 'manual' keeps every existing number (zeros); optimizeEverything / designAero switch to 'derived'; v6's 21-deg wishbone apex makes its derived compliance huge - the fresh geometry's is sane
    'linkTube_mm', [15.875 1.245], ...   % REAL candidate: 5/8 x 0.049 in 4130 for the wishbone legs / tie rod
    'rodEndStiffness_Npmm', 25000, ...   % PLACEHOLDER radial stiffness of a 5/16 in rod end (two per link)
    'pickupStiffness_Npmm', 15000, ...   % PLACEHOLDER chassis pickup tab (usually the softest item - measure it)
    'uprightStiffness_Npmm', 40000);     % PLACEHOLDER upright at the ball joints

%% Reference conditions and solver numerics --------------------------------
car.ref.latAccel_g          = 1.5;    % reference cornering condition for the kinematics reports
car.ref.wheelVelocity_mmps  = 150;    % reference wheel velocity for the damper-force estimate
car.sim.V_grid_mps = 0:0.25:45;       % GGV speed grid
car.sim.n_loops    = 3;               % backward/forward passes on closed tracks
car.sim.mesh_m     = 1.0;             % track mesh
car.sim.kinThetaVec_deg = linspace(-25, 25, 101);   % lower-wishbone sweep for the kinematic curves
% 24 Oct 2026 - optimal driving, part 2: the racing LINE (lapsim/computeRacingLine.m, runEvent opts.racingLine).
% OFF by default: every event / test / sweep number in the suite is a centreline number; switch it on to
% see what a perfect driver finds from line choice alone (res.racingLine.gain_s).
car.sim.racingLine.enabled   = false;    % drive the optimal line inside the lane (Autocross / Endurance only)
car.sim.racingLine.method    = 'time';   % 'curvature' = one min-curvature solve | 'time' = speed-weighted fixed point (2-3 passes)
car.sim.racingLine.maxIter   = 3;        % path solves in 'time' mode (incl. the min-curvature start)
car.sim.racingLine.smoothing = 0;        % moving-average window on the offset profile, m (0 = none)
car.sim.racingLine.margin_m  = 0.3 + car.geometry.overallWidth_m / 2;   % kept from each cone line: the CG path of a car with WIDTH (DERIVED)
car.sim.racingLine.cache     = true;     % reuse a line computed for the same track + car within the session
% 24 Oct 2026 - optimal driving, part 3: the DRIVER (lapsim/transient/transientLapSim.m preview driver; skill also
% scales the QSS envelope in build_ggv). Defaults reproduce the former hard-coded values - all PLACEHOLDER.
car.driver.skill             = 1.0;      % fraction of the G-G-V envelope used (1 = the perfect QSS driver; a good amateur ~0.95)
car.driver.previewTime_s     = 0.25;     % steering look-ahead = previewTime x speed (clamped 1.5-8 m)
car.driver.steerRateMax_degps = 1000;    % handwheel rate limit (typical human peak ~1000 deg/s); applied at the road wheel via the overall ratio
car.driver.reactionDelay_s   = 0.04;     % first-order lag of the driver's arm on the steer command
car = carRederiveTotals(car);         % the mass model's scalars (14 Oct 2026)
end
