function M = transientBuildModel_nvOrig(car, veh)
%TRANSIENTBUILDMODEL Precompute everything the transient (7-DOF two-track)
% solver needs from a car struct: masses and inertias, geometry, the
% spring / damper / anti-roll-bar characteristics at the wheel, the
% kinematic lookups (camber and toe vs travel, roll-centre height vs roll,
% anti-dive / anti-squat), the tyre parameters, the powertrain torque
% tables, brake capacities and aero. All lookups are on UNIFORM grids so
% the derivative function can use lut1.m (no interp1 in the loop).
%
%   M = transientBuildModel(car)          builds the vehicle first
%   M = transientBuildModel(car, veh)     reuses build_vehicle(car)
%
% Model (see transientDerivs.m for the equations):
%   sprung body : heave z, roll phi (+ = left side down), pitch theta
%                 (+ = nose down), planar u, v, r, yaw psi, position X, Y
%   unsprung    : four wheel spins omega_i, rigid to the road (no tyre spring)
%   tyres       : MF 5.2 (tires/tireForces.m) with first-order lateral force
%                 and longitudinal slip relaxation states per wheel, optional
%                 bulk-temperature state per wheel (grip vs temperature),
%                 linear elastokinematic compliance (toe / camber vs force)
%   diff        : (8 Nov 2026) clutch-pack locking law for every diff_type, M.lsd* (lsdFromDriveline.m)
%   road        : cosine bumps (car.transient.road) and an optional ISO 8608 random two-track profile
%                 (car.transient.roadPSD from vd/road/roadProfilePSD.m; needs car.transient.unsprungDof)
%   tyre p      : MF 6.1 pressure terms live in tireForces.m; the radial rate scales with pfz1 here
%   suspension  : wheel rate from the motion-ratio curve, Ohlins damper
%                 force curve at the wheel, ARB roll stiffness, static
%                 preload; camber/toe from the corner sweeps; geometric
%                 (roll-centre) lateral transfer and anti-geometry
%                 longitudinal transfer applied straight to the tyres
if nargin < 2 || isempty(veh), veh = build_vehicle(car); end
% the CAR argument wins (2026-10-05: it used to be silently replaced by
% veh.car, so a caller changing a model-only field - thermal, compliance,
% dampers - on the car without rebuilding veh got the old model)
if isempty(car), car = veh.car; end
car = carDerive(car);                                   % always: re-validates the cache key, so a stale car.derived from another geometry is never used (cheap on a hit)
d = car.derived; vp = carToVp(car); g = 9.81;
M = struct();
M.g = g;
% ---- masses / inertias ----
M.m   = veh.mass_total;
M.mu  = car.mass.unsprungPerCorner_kg * ones(1, 4);
M.ms  = M.m - sum(M.mu);
M.Izz = car.mass.Izz_kgm2;
M.Ixx = car.mass.Ixx_kgm2;
M.Iyy = car.mass.Iyy_kgm2;
M.Iw  = car.mass.wheelInertia_kgm2 * ones(1, 4);
% per-corner unsprung masses / spin inertias from the component table when it is live (4 Nov 2026: the rear carries the
% CV and half shaft, so front and rear differ - mass/unsprungModel.m)
if isfield(car.mass, 'useComponents') && car.mass.useComponents && isfield(car.mass, 'components')
    Pm = massProperties(car);
    if all(isfinite(Pm.unsprung_kg)), M.mu = Pm.unsprung_kg; M.ms = M.m - sum(M.mu); end
end
% ---- geometry (x forward, y left, z up; body frame at the total CG) ----
L = veh.wheelbase; w = veh.weight_dist_front;
M.L = L; M.a = L * (1 - w); M.b = L * w;             % a = CG -> front axle
M.tF = veh.track_front; M.tR = veh.track_rear;
M.x = [M.a M.a -M.b -M.b];                            % corner x positions
M.y = [M.tF/2 -M.tF/2 M.tR/2 -M.tR/2];                % corner y positions (left +)
M.sgn = [1 -1 1 -1];                                  % left = +1
M.h  = veh.cg_height;                                 % total CG height
zU = car.mass.unsprungCgHeight_m;
M.zU = zU;                                            % unsprung CG height (its lateral / longitudinal inertia acts here)
M.hs = (M.m * M.h - sum(M.mu) * zU) / M.ms;           % sprung CG height
M.R  = veh.wheel_radius;
% static loads: the sprung mass has its own longitudinal CG (the unsprung
% masses sit at the axles), so the spring preloads follow the SPRUNG CG
M.Wu = M.mu * g;
M.as = (M.m * M.a - (M.mu(3) + M.mu(4)) * L) / M.ms;  % sprung CG -> front axle (unsprung at x=+a and x=-b)
M.bs = L - M.as;
M.xs = [M.as M.as -M.bs -M.bs];                        % corner x positions relative to the SPRUNG CG (pitch moments)
Wsf = M.ms * g * M.bs / L; Wsr = M.ms * g * M.as / L;
M.Ws = [Wsf/2 Wsf/2 Wsr/2 Wsr/2];                      % static sprung load per corner (spring preload)
% ---- roll centres vs |roll| (uniform grid) and anti-geometry ----
rc = d.rollCurves;
M.rollGrid0 = 0; M.rollGridD = 0.05;                  % deg
rg = 0:M.rollGridD:6;
M.hRCF = interp1(rc.rollF, rc.rcHeightF_mm / 1000, rg, 'linear', 'extrap');
M.hRCR = interp1(rc.rollR, rc.rcHeightR_mm / 1000, rg, 'linear', 'extrap');
M.antiDive = d.antiDiveFront_pct / 100;
M.antiSquat = d.antiSquatRear_pct / 100;
M.antiLift = d.antiLiftRear_pct / 100;
M.brakeFracFront = car.setup.brakeBiasFront;
% ---- suspension at the wheel, vs wheel travel (uniform grid, mm) ----
M.trvGrid0 = -80; M.trvGridD = 1;                     % mm
tg = M.trvGrid0:M.trvGridD:80;
cF = d.travelCurves.front; cR = d.travelCurves.rear;
mrF = interp1(cF.travel_mm, cF.motionRatio, tg, 'linear', 'extrap');
mrR = interp1(cR.travel_mm, cR.motionRatio, tg, 'linear', 'extrap');
mrF(~isfinite(mrF)) = d.motionRatioFront; mrR(~isfinite(mrR)) = d.motionRatioRear;
M.kwF = car.setup.springRateFront_Npmm * 1000 .* mrF.^2;   % N/m wheel rate vs travel
M.kwR = car.setup.springRateRear_Npmm  * 1000 .* mrR.^2;
% spring force at the wheel = integral of the wheel rate over travel (the
% secant kw*trv would overstate the force where the motion ratio rises)
tgM = tg / 1000; i0 = find(tg == 0, 1);
FkF = cumtrapz(tgM, M.kwF); FkF = FkF - FkF(i0);
FkR = cumtrapz(tgM, M.kwR); FkR = FkR - FkR(i0);
M.mrF0 = abs(d.motionRatioFront); M.mrR0 = abs(d.motionRatioRear);
M.camF = interp1(cF.travel_mm, cF.camber_deg, tg, 'linear', 'extrap');   % chassis camber, left wheel, SAE sign
M.camR = interp1(cR.travel_mm, cR.camber_deg, tg, 'linear', 'extrap');
M.toeF = interp1(cF.travel_mm, cF.toe_deg, tg, 'linear', 'extrap');      % toe-out positive, left wheel
M.toeR = interp1(cR.travel_mm, cR.toe_deg, tg, 'linear', 'extrap');
M.toeStatic = [car.setup.staticToeFront_deg car.setup.staticToeRear_deg];
% damper force at the WHEEL vs wheel compression velocity (uniform grid, m/s)
M.vwGrid0 = -3; M.vwGridD = 0.01;
vw = M.vwGrid0:M.vwGridD:3;
M.FdF = M.mrF0 * computeDamperForce(M.mrF0 * vw * 1000, vp);   % N, + in compression
M.FdR = M.mrR0 * computeDamperForce(M.mrR0 * vw * 1000, vp);
M.KarbF = car.setup.arbFront_NmPerDeg * 180/pi;      % N m / rad
M.KarbR = car.setup.arbRear_NmPerDeg  * 180/pi;
% column tables for lut1m (FL FR RL RR)
M.kwTab  = [M.kwF(:) M.kwF(:) M.kwR(:) M.kwR(:)];
M.FkTab  = [FkF(:) FkF(:) FkR(:) FkR(:)];              % N, spring force above preload vs travel
M.camTab = [M.camF(:) M.camF(:) M.camR(:) M.camR(:)];
M.toeTab = [M.toeF(:) M.toeF(:) M.toeR(:) M.toeR(:)];
M.FdTab  = [M.FdF(:) M.FdF(:) M.FdR(:) M.FdR(:)];
M.hRCTab = [M.hRCF(:) M.hRCR(:)];
M.travelMax = [d.strokeFront.usableBumpMm, d.strokeFront.usableDroopMm, d.strokeRear.usableBumpMm, d.strokeRear.usableDroopMm] / 1000;
M.bumpStopRate = 2e6;                                  % N/m beyond the usable travel (soft stop)
% ---- tyres ----
M.tp = forceModelTire(veh.tire);       % 15 Nov 2026: force-model fields only (see forceModelTire)
if ~(isfield(M.tp, 'model') && strcmp(M.tp.model, 'mf52'))
    error('transientBuildModel:tyre', 'The transient model needs the MF 5.2 tyre model (car.tires = tire_params_mf52()).');
end
M.sigmaY = M.tp.sigma_y0; M.sigmaX = M.tp.sigma_x0;
M.tpLim = [M.tp.valid.Fz(2), M.tp.valid.alpha_deg, M.tp.valid.kappa, M.tp.valid.camber_deg(1), M.tp.valid.camber_deg(2)];
M.Crr = getfield_or(veh, 'rolling_resistance_coeff', 0);
% ---- aero ----
ap = veh.aero;
% 14 Oct 2026: the coefficients at the STATIC ride heights through the aero
% map (so the rear-wing angle setup variable is seen here too); the
% transient body does not yet move the map with its heave
[ClA0, CdA0, cop0] = aeroMap(ap, getfield_or(ap, 'rideHeightFront_mm', 35), getfield_or(ap, 'rideHeightRear_mm', 45));
M.CLA = ClA0; M.CDA = CdA0; M.rho = ap.rho_air; M.CoP = cop0;
% ---- powertrain ----
ep = veh.engine; dl = veh.driveline;
M.rpmGrid0 = 0; M.rpmGridD = 50;
rpm = M.rpmGrid0:M.rpmGridD:20000;                    % fixed length so the MEX build never sees a size change
Twot = engine_torque_restricted(max(rpm, ep.idle_rpm), ep);
Twot(rpm > ep.redline_rpm) = 0;                       % rev limiter
M.Twot = Twot;
try
    Tf = engine_friction_torque(max(rpm, ep.idle_rpm), ep);
catch
    Tf = 0.08 * max(Twot) * ones(size(rpm));
end
M.Tclosed = -abs(Tf);                                  % closed-throttle engine braking
M.redline = ep.redline_rpm; M.minRpm = ep.min_usable_rpm; M.launchRpm = ep.launch_rpm; M.idleRpm = ep.idle_rpm;
M.nGears = dl.n_gears;
M.ratio = arrayfun(@(k) gear_total_ratio(k, dl), 1:dl.n_gears);
M.eta = dl.driveline_efficiency;
M.Ie = getfield_or(dl, 'crank_inertia_kgm2', 0);
M.TBR = getfield_or(dl, 'diff_torque_bias_ratio', NaN);
% differential (8 Nov 2026): every diff_type in the clutch-pack form dT_max = Tpre + S |Tin|
% (powertrain/driveline/lsdFromDriveline.m, lsdParams.m; DESIGN.md sec 1.3). 'open' = 0, 'locked' = a spool
% (finite 1e7 N m cap), 'lsd' = the legacy TBR with S = (TBR-1)/(TBR+1) both ways (same magnitude as the old
% tanh law's lockFrac), 'clutchpack' = ramp angles / preload / friction (car.powertrain.driveline.lsd).
Ld = lsdFromDriveline(dl, M.R);
M.lsdSd = Ld.Sd; M.lsdSc = Ld.Sc; M.lsdSdS = Ld.SdS; M.lsdScS = Ld.ScS;   % dynamic / static locking fractions [-]
M.lsdTpre = Ld.Tpre; M.lsdTpreS = Ld.TpreS;                               % dynamic / static preload torque [N m]
M.lsdPreMax = Ld.preloadMax;                                               % 1: dT = max(Tpre, S Tin), 0: additive
M.lsdOmStick = Ld.omStick_radps;                                           % rad/s: static coefficient below this slip
M.lsdHorizon = Ld.lockHorizon_s;                                           % s: a stuck diff removes residual slip over this time
M.lockFrac = Ld.Sd;                                                        % kept for readers of the old field (info only)
% ignition cut (8 Nov 2026): 1 = a cut cylinder keeps its friction / pumping torque (Te = (1-f) Te_fired + f Tclosed);
% 0 (default, the QSS convention) = the cut fraction scales the fired torque only
M.cutFriction = double(getfield_or(dl, 'cutKeepsFriction', false));
M.driveFront = strcmpi(veh.drive_layout, 'FWD') || strcmpi(veh.drive_layout, 'AWD');
M.driveRear  = strcmpi(veh.drive_layout, 'RWD') || strcmpi(veh.drive_layout, 'AWD');
% best gear vs speed (same rule the QSS uses)
M.vGrid0 = 0; M.vGridD = 0.25;
vg = M.vGrid0:M.vGridD:50;
[~, ~, gearUsed] = wheel_force_at_speed(max(vg, 0.3), ep, dl, M.R);
M.gearLUT = gearUsed;
M.shiftTime = getfield_or(dl, 'shift_cut_s', 0.08);    % s of torque cut per shift (car.powertrain.driveline.shift_cut_s)
% ---- brakes: hardware capacity per axle at max pedal force ----
[FhwF, FhwR] = brake_torque_capacity(veh);
M.TbrakeMax = [FhwF/2 FhwF/2 FhwR/2 FhwR/2] * M.R;     % N m per wheel at full pedal
% ---- steering ----
M.maxSteerKinematic = deg2rad(d.maxSteerOuter_deg);    % what the rack can actually reach (v6: ~9 deg - a design finding)
M.maxSteer = deg2rad(max(d.maxSteerOuter_deg, 20));    % driver limit: floor of 20 deg so the model itself can be validated
                                                       % (transientLapSim opts.maxSteer_deg overrides; res reports if the kinematic limit was exceeded)
M.maxSteerRate = deg2rad(600);
% Ackermann (5 Nov 2026, MR002F - team: steering must count in the scoring because a human drives the car). Until now
% both front wheels took the same road-wheel angle (parallel steer). The front corner's own rack-to-toe grid
% (carDerive: left-wheel toe at rack -half, -half/2, 0, +half/2, +half) gives each wheel's steer, + = left turn:
%   left  dL(r) = toeL(r) - toeL(0)           right  dR(r) = -(toeL(-r) - toeL(0))   (mirror)
% The driver's command delta is the MEAN front road-wheel angle (dL + dR)/2; ackTab holds each wheel's departure from
% it (dL - delta, dR - delta) on a uniform delta grid for lut1m. Parallel steer (zeros) when the grid failed to solve.
M.ackGrid0 = 0; M.ackGridD = 1; M.ackTab = zeros(2, 2);
tl = getfield_or(d, 'steerToeLeftGrid_deg', []);
if getfield_or(getfield_or(car, 'sim', struct()), 'parallelSteer', false), tl = []; end   % car.sim.parallelSteer: old behaviour
if numel(tl) == 5 && all(isfinite(tl))
    t0 = tl(3); dL = tl - t0; dR = -(fliplr(tl) - t0); dm = (dL + dR) / 2;
    if all(diff(dm) > 0) || all(diff(dm) < 0)
        [dms, o] = sort(dm); g = linspace(dms(1), dms(end), 41);
        DL = interp1(dms, dL(o) - dms, g, 'pchip'); DR = interp1(dms, dR(o) - dms, g, 'pchip');
        M.ackGrid0 = g(1) * pi/180; M.ackGridD = (g(2) - g(1)) * pi/180; M.ackTab = [DL(:) DR(:)] * pi/180;
    end
end
% 16 Nov 2026 (Ackermann study, Step 7 input): car.steering.ackermannPct overrides the kinematic grid with a percent
% Ackermann about the same mean road-wheel angle: inner = outer + p/100 x (ideal inner - outer), the ideal from
% cot(outer) - cot(inner) = track / wheelbase (both wheels steering about one turn centre on the rear axle line).
% 0 = parallel, 100 = full geometric Ackermann, < 0 = anti-Ackermann. Absent / NaN = the corner geometry (MR002F: ~0 %).
pAck = getfield_or(getfield_or(car, 'steering', struct()), 'ackermannPct', NaN);
if isscalar(pAck) && isfinite(pAck)
    [M.ackGrid0, M.ackGridD, M.ackTab] = ackermannTable(pAck, car.geometry.wheelbase_m, car.geometry.trackFront_m, ...
        rad2deg(M.maxSteer));
end
M.vMin = 0.5;                                          % m/s floor for slip definitions
% ---- elastokinematic compliance (hp.compliance, PLACEHOLDER zeros until measured) ----
% per-wheel: toe (toe-out positive) / camber (SAE) change per N of OUTBOARD
% lateral tyre force, applied to the previous step's relaxed force (see
% transientDerivs.m). hp.compliance.toePerMz is NOT used: the aligning
% moment is an algebraic output of the same tyre call, so a toe-per-Mz term
% would need its own relaxed state - left for when the team has rig data.
[cF, cR] = carCompliance(car);          % (24 Oct 2026) derived from the structure by default, car/carCompliance.m
M.compToeFy  = [cF.toePerFy    cF.toePerFy    cR.toePerFy    cR.toePerFy];      % deg / N
M.compCamFy  = [cF.camberPerFy cF.camberPerFy cR.camberPerFy cR.camberPerFy];   % deg / N
% the frame twist: each axle rolls phi * rollFactor (car/carDerive.m, 24 Oct 2026)
dd = getfield_or(car, 'derived', struct());
M.rollFactorF = getfield_or(dd, 'rollFactorFront', 1); M.rollFactorR = getfield_or(dd, 'rollFactorRear', 1);
% ---- tyre thermal model (car.tires.thermal, off by default) ----
th = getfield_or(car.tires, 'thermal', struct());
M.thermalOn = double(getfield_or(th, 'enabled', false));
M.tyreC     = getfield_or(th, 'heatCapacity_JpK', 2500);     % J/K bulk tread + carcass
M.tyreH0    = getfield_or(th, 'convection0_WpK', 15);       % W/K at rest
M.tyreH1    = getfield_or(th, 'convectionPerSpeed_WpKpmps', 3);   % W/K per m/s
M.tyreTamb  = getfield_or(th, 'ambient_C', 25);
M.tyreT0    = getfield_or(th, 'initial_C', 25);              % cold start
M.tyreTopt  = getfield_or(th, 'optimum_C', 75);
M.tyreTw    = getfield_or(th, 'width_C', 40);                % +- width of the grip bell
M.tyreKT    = getfield_or(th, 'gripLoss', 0.2);              % grip multiplier = 1 - kT*((T-Topt)/width)^2, floor 0.6
M.nStates = 28;
% ---- unsprung heave DOFs (4 Nov 2026, MR004): car.transient.unsprungDof = true adds per-corner unsprung vertical
% position / velocity (states 29-32 zu, 33-36 zudot) on a tyre vertical spring + damper, so the tyre load follows
% the wheel (wheel hop, load variation over kerbs / bumps). false (default) keeps the rigid-to-road 28-state model.
tr = getfield_or(car, 'transient', struct());
M.unsprungDof = double(getfield_or(tr, 'unsprungDof', false));
M.kt = getfield_or(car.tires, 'verticalRate_Npmm', 140) * 1000 * ones(1, 4);          % N/m tyre radial rate
M.kt = M.kt * (1 + getfield_or(car.tires, 'pfz1', 0) * tirePressureIncrement(car.tires));   % MF 6.1 pressure term (tires/tirePressureIncrement.m)
M.ct = getfield_or(car.tires, 'verticalDamping_Nspm', 300) * ones(1, 4);              % N s/m tyre damping (PLACEHOLDER)
% road: up to 8 cosine bumps / kerbs at ground positions (global X, Y, radius m, height m); n = how many are active
rd = getfield_or(tr, 'road', struct());
M.roadN = double(getfield_or(rd, 'n', 0)); M.roadX = zeros(1, 8); M.roadY = zeros(1, 8); M.roadR = ones(1, 8); M.roadH = zeros(1, 8);
for k = 1:min(M.roadN, 8)
    M.roadX(k) = rd.X(k); M.roadY(k) = rd.Y(k); M.roadR(k) = rd.R(k); M.roadH(k) = rd.H(k);
end
% random road (8 Nov 2026): ISO 8608 / Heissing eq 2.144 two-track profile from vd/road/roadProfilePSD.m
% (car.transient.roadPSD = that struct), on a straight road through (X0, Y0) at heading psi, periodic in its length.
% Off: 2-point zero tables (the MEX is compiled with variable-length road tables, transientCompile.m).
rp = getfield_or(tr, 'roadPSD', []);
M.roadPsdOn = 0; M.roadX0 = 0; M.roadY0 = 0; M.roadPsi = 0; M.roadDx = 1; M.roadLen = 1; M.roadTrack = 1;
M.roadZL = [0 0]; M.roadZR = [0 0]; M.roadSL = [0 0]; M.roadSR = [0 0];
if ~isempty(rp)
    if M.unsprungDof < 0.5
        error('transientBuildModel:roadNeedsUnsprung', ['car.transient.roadPSD needs the unsprung heave DOFs ' ...
            '(car.transient.unsprungDof = true): the 28-state model has no tyre spring to feel the road.']);
    end
    req = {'zL', 'zR', 'dzL', 'dzR', 'dx', 'length', 'track'};
    for k = 1:numel(req)
        if ~isfield(rp, req{k}), error('transientBuildModel:roadPSD', 'car.transient.roadPSD lacks field %s (build it with roadProfilePSD.m).', req{k}); end
    end
    M.roadPsdOn = 1; M.roadDx = rp.dx; M.roadLen = rp.length; M.roadTrack = rp.track;
    M.roadZL = rp.zL(:).'; M.roadZR = rp.zR(:).'; M.roadSL = rp.dzL(:).'; M.roadSR = rp.dzR(:).';
    M.roadX0 = getfield_or(rp, 'X0', 0); M.roadY0 = getfield_or(rp, 'Y0', 0); M.roadPsi = getfield_or(rp, 'psi', 0);
end
if M.unsprungDof > 0.5, M.nStates = 36; end
% (state names: transientStateNames.m - kept out of M so M stays MEX-friendly)
M.useMex = false;                                      % set by transientLapSim when transientDerivs_mex exists
end

function tp = forceModelTire(tp)
% The compiled step (transientStep_mex, transientCompile) fixes the struct TYPE of M.tp: its field names in order.
% Descriptive tyre data - identity, catalogue dimensions, mass - is read when the car is built (carMR001: loaded
% radius, unsprung mass) and by the ledger, never by the force model (tireForces). A spec tyre that carried it
% (MR002F / MR002G: 58 fields vs the compiled 53) failed transientMexOk and ran every 7-DOF / yaw-moment diagram at
% MATLAB speed, silently (15 Nov 2026; measured x1.7 on one MR002G diagram, identical ay to 1e-9). rmfield keeps the
% remaining fields in their original order, which the MEX also requires.
% Uncertainty statements (tires.gripUncertainty, L-S5-tyreGrip) are spec data for stageMonteCarlo, not force model.
desc = {'identity', 'mass_kg', 'rimWidth_in', 'treadWidth_mm', 'unloadedDiameter_mm'};
f = fieldnames(tp);
tp = rmfield(tp, [intersect(f, desc); f(endsWith(f, 'Uncertainty'))]);
end

function [g0, gD, tab] = ackermannTable(p, L, T, dmax)
% per-wheel departures from the mean road-wheel angle for p % Ackermann (see the note at the call); left turn = +
g = linspace(-dmax, dmax, 41); DL = zeros(size(g)); DR = DL;
for k = 1:numel(g)
    dm = abs(g(k)); if dm < 1e-6, continue, end
    f = @(o) (o + innerOf(o)) / 2 - dm;
    o = fzero(f, [0, min(2 * dm, 80)]); i = innerOf(o);    % anti-Ackermann (p < 0): the outer wheel is above the mean
    if g(k) > 0, DL(k) = i - dm; DR(k) = o - dm; else, DL(k) = -(o - dm); DR(k) = -(i - dm); end
end
g0 = deg2rad(g(1)); gD = deg2rad(g(2) - g(1)); tab = deg2rad([DL(:) DR(:)]);
    function i = innerOf(o)
        if o < 1e-9, i = 0; return, end
        ideal = acotd(cotd(o) - T / L);
        i = o + p / 100 * (ideal - o);
    end
end
