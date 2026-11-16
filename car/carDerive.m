function car = carDerive(car, level, force)
%CARDERIVE Solve the suspension kinematics of a car and attach everything
% the rest of the suite needs as car.derived (cached - see below).
%
%   car = carDerive(car)              level 'standard' (default)
%   car = carDerive(car, 'quick')     no packaging grid (fastest)
%   car = carDerive(car, 'full')      fine packaging grid (report quality)
%   car = carDerive(car, level, true) ignore the cache
%
% This is the in-memory replacement for the old CSV hand-off
% (exportVehicleDynamicsForLTS -> import_susp_sim_export): the suspension
% leads, the lap sim follows. car.derived holds
%   sweepFront/sweepRear      corner sweeps (camber, toe, caster, KPI, RC,
%                             scrub, trail, damper length, motion ratio vs travel)
%   handoff                   the exportVehicleDynamicsForLTS package (all
%                             hand-off scalars, both unit systems)
%   LLTD_front, rollGradient_degPerG, rcHeightFront_m/Rear_m,
%   rollCamberCoeffFront/Rear, rollSteerFront/Rear_degPerDeg,
%   motionRatioFront/Rear (+Valid), wheelRateFront/Rear_Npmm,
%   KphiFront/Rear_NmPerDeg, pctRollStiffnessFront, rideFreqFront/Rear_Hz,
%   strokeFront/strokeRear    computeShockStrokeUsage reports (usable travel)
%   chassisSIS                Side-Impact keep-out screen (computeChassisPackaging)
%   packagingFront/Rear       link-to-tyre clearance (level >= 'standard')
%   rules                     checkRulesGate result (V.1.2, V.1.3.2, V.3.1.1, V.1.4.2)
%   key, level, timestamp, solveTime_s
%
% CACHE: keyed on a hash of everything the kinematics depend on (hardpoints,
% tyre radius/width, static camber, springs, ARB, damper stroke, masses,
% CG, chassis envelope). Held in memory for the session and in
% car/cache/derived_<key>.mat across sessions. A sweep that only changes
% setup values NOT in the key (e.g. brake bias, aero, tyre mu) never
% re-solves the linkage.
%
% KINEMATIC OVERRIDE (16 Nov 2026): a car carrying car.kinOverride (rollCamberCoeff [F R], rcHeight_m [F R], antiDive,
% antiSquat; NaN = keep) gets those quantities set on car.derived AFTER the cache (car/applyKinOverride.m), so the cache
% never holds an override and a repeated call is idempotent (target-based). opt/rankingStudyV2.m prices the corner
% quantities with it (ranking v2, user 16 Nov 2026: "Re-price").
if nargin < 2, level = []; end
if nargin < 3, force = []; end
car = carDeriveCore(car, level, force);
if isfield(car, 'kinOverride') && isstruct(car.kinOverride) && ~isempty(fieldnames(car.kinOverride))
    car.derived = applyKinOverride(car.derived, car.kinOverride, car);
end
end

function car = carDeriveCore(car, level, force)
% the kinematics derivation with its cache (the body of carDerive before 16 Nov 2026, unchanged)
if nargin < 2 || isempty(level), level = 'standard'; end
if nargin < 3 || isempty(force), force = false; end
levels = {'quick', 'standard', 'full'};
level = validatestring(level, levels);
lvl = find(strcmp(level, levels));

key = carDerivedKey(car);
if ~force && isfield(car, 'derived') && isfield(car.derived, 'key') ...
        && strcmp(car.derived.key, key) && car.derived.levelIdx >= lvl
    return
end
persistent memo
if isempty(memo), memo = containers.Map('KeyType', 'char', 'ValueType', 'any'); end
cacheDir = fullfile(fileparts(mfilename('fullpath')), 'cache');
cacheFile = fullfile(cacheDir, ['derived_' key '.mat']);
if ~force
    if memo.isKey(key) && memo(key).levelIdx >= lvl
        car.derived = memo(key); return
    end
    if exist(cacheFile, 'file')
        S = load(cacheFile);
        if isfield(S, 'derived') && isfield(S.derived, 'levelIdx') && S.derived.levelIdx >= lvl
            car.derived = S.derived; memo(key) = S.derived; return
        end
    end
end

t0 = tic;
[hpF, hpR] = carHardpoints(car);
vp = carToVp(car);
thetaVec = car.sim.kinThetaVec_deg;
dF = deriveCornerGeometry(hpF);
dR = deriveCornerGeometry(hpR);
sweepF = runCornerSweep(hpF, dF, thetaVec, 0);
sweepR = runCornerSweep(hpR, dR, thetaVec, 0);
pkg = exportVehicleDynamicsForLTS(hpF, hpR, vp, '', sweepF, sweepR);

d = struct();
d.key = key; d.level = level; d.levelIdx = lvl;
d.sweepFront = sweepF;  d.sweepRear = sweepR;
d.handoff = pkg;
d.motionRatioFront = pkg.motionRatioFront;   d.motionRatioRear = pkg.motionRatioRear;
d.motionRatioValid = pkg.motionRatioValid;
d.wheelRateFront_Npmm = pkg.wheelRateFrontNpmm;  d.wheelRateRear_Npmm = pkg.wheelRateRearNpmm;
d.KphiFront_NmPerDeg = pkg.KphiFrontNmPerDeg;    d.KphiRear_NmPerDeg = pkg.KphiRearNmPerDeg;
d.pctRollStiffnessFront = pkg.pctRollStiffnessFront;
d.LLTD_front = pkg.LLTD_front;
% 24 Oct 2026 - chassis torsional stiffness in series with the axle roll
% stiffnesses (vd/chassisComplianceLLTD.m): a finite car.chassis.
% torsionalStiffness_NmPerDeg pulls the elastic split from Kf/(Kf+Kr) toward
% the sprung-mass roll-moment split; absent or inf leaves it exactly as above
d.LLTD_front_rigid = pkg.LLTD_front;
Kc = getfield_or(getfield_or(car, 'chassis', struct()), 'torsionalStiffness_NmPerDeg', inf);
if isscalar(Kc) && isfinite(Kc)
    a_f = car.mass.frontFraction;
    if getfield_or(car.mass, 'useComponents', false) && isfield(car.mass, 'components')
        P = massProperties(car);
        a_f = 1 - P.sprungCg_mm(1) / (1000 * car.geometry.wheelbase_m);
    end
    [d.LLTD_front, d.chassisCompliance] = chassisComplianceLLTD(d.KphiFront_NmPerDeg, d.KphiRear_NmPerDeg, Kc, a_f);
else
    d.chassisCompliance = struct('Kc_NmPerDeg', inf, 'LLTD_rigid', pkg.LLTD_front, 'a_f', car.mass.frontFraction, 'twist', 0);
end
d.rollGradient_degPerG = pkg.roll_gradient_deg_per_g;
d.rcHeightFront_m = pkg.roll_center_height_front_m;
d.rcHeightRear_m  = pkg.roll_center_height_rear_m;
d.rollCamberCoeffFront = pkg.roll_camber_coeff_front;
d.rollCamberCoeffRear  = pkg.roll_camber_coeff_rear;
d.rollSteerFront_degPerDeg = pkg.roll_steer_front_deg_per_deg;
d.rollSteerRear_degPerDeg  = pkg.roll_steer_rear_deg_per_deg;
% ride frequencies (tyre in series), sprung corner masses
sprung = vp.totalMass - 4 * vp.unsprungMassPerCorner;
d.sprungCornerMassFront_kg = sprung * vp.frontWeightFraction / 2;
d.sprungCornerMassRear_kg  = sprung * (1 - vp.frontWeightFraction) / 2;
d.rideFreqFront_Hz = computeRideFrequency(d.wheelRateFront_Npmm, d.sprungCornerMassFront_kg, vp.tireVerticalRate);
d.rideFreqRear_Hz  = computeRideFrequency(d.wheelRateRear_Npmm,  d.sprungCornerMassRear_kg,  vp.tireVerticalRate);
% usable travel (V.3.1.1) from the damper stroke
d.strokeFront = computeShockStrokeUsage(sweepF.damperLength, vp.shockStrokeMax, sweepF.wheelTravel, vp);
d.strokeRear  = computeShockStrokeUsage(sweepR.damperLength, vp.shockStrokeMax, sweepR.wheelTravel, vp);
d.usableTravelFront_mm = d.strokeFront.usableTotalMm;
d.usableTravelRear_mm  = d.strokeRear.usableTotalMm;
% chassis side-impact keep-out screen (fixed points only - cheap)
d.chassisSIS = computeChassisPackaging(hpF, hpR, vp);
% link-to-tyre packaging clearance over a steer x bump grid
d.packagingFront = struct('minClearanceMm', NaN, 'minClearanceLink', '', 'lowestZ', NaN);
d.packagingRear  = d.packagingFront;
if lvl >= 2
    if lvl == 3, nT = 15; nR = 9; else, nT = 7; nR = 3; end
    winF = [-d.strokeFront.usableDroopMm, d.strokeFront.usableBumpMm];
    winR = [-d.strokeRear.usableDroopMm,  d.strokeRear.usableBumpMm];
    gridF = runSteerBumpGrid(hpF, dF, linspace(-25, 25, nT), linspace(-15, 15, nR));
    gridR = runSteerBumpGrid(hpR, dR, linspace(-25, 25, nT), 0);
    d.packagingFront = computePackagingClearance(hpF, gridF, winF);
    d.packagingRear  = computePackagingClearance(hpR, gridR, winR);
    d.packagingFront.grid = gridF;  d.packagingRear.grid = gridR;
end
% --- Phase 2: kinematic curves for the lap simulators ---------------------
% (a) roll: camber-to-ground / toe of the OUTER and INNER wheel and the
%     paired roll-centre height vs body roll angle, both axles (replaces the
%     constant roll-camber coefficient and the static RC height in the QSS
%     load-transfer and tyre-camber models; runLateralGSweep's own method)
d.rollCurves = rollCurves(hpF, hpR);
% (b) anti-geometry at ride (transient model: how much longitudinal transfer
%     bypasses the springs)
pF0 = sweepF.pose{findClosestIndex(sweepF.thetaL, 0)};
pR0 = sweepR.pose{findClosestIndex(sweepR.thetaL, 0)};
d.antiDiveFront_pct = computeAntiGeometry(hpF, pF0, vp, 'antiDiveFront');
d.antiSquatRear_pct = computeAntiGeometry(hpR, pR0, vp, 'antiSquatRear');
d.antiLiftRear_pct  = computeAntiGeometry(hpR, pR0, vp, 'antiLiftRear');
% (c) per-corner travel curves in one place (transient model lookups)
d.travelCurves = struct('front', curvesOf(sweepF), 'rear', curvesOf(sweepR));
% (d) buildability metrics the ranked design targets check (8 Oct 2026):
% kingpin length, apex angles, pivot inclination, heave camber, ground
% clearance, rim packaging of the upright points, pickup standoff
d.linkageFront = computeLinkageGeometry(hpF, vp, sweepF);
d.linkageRear  = computeLinkageGeometry(hpR, vp, sweepR);
d.trailFront_mm = interp1(sweepF.wheelTravel(sweepF.converged), sweepF.casterTrail(sweepF.converged), 0, 'linear', 'extrap');
d.trailRear_mm  = interp1(sweepR.wheelTravel(sweepR.converged), sweepR.casterTrail(sweepR.converged), 0, 'linear', 'extrap');
% steering: max outer-wheel steer at full rack travel (both directions),
% for the hairpin check in rules/checkRules.m (D.11.1.1.d)
half = car.steering.rackTravel_mm / 2;
% march outward through half lock (2026-10-05: a single jump from 0 to full
% lock failed to converge on long-travel racks and quietly reported the
% other side only; the optimizer's four-point grid converged on the same geometry)
gS = runSteerBumpGrid(hpF, dF, 0, [-half, -half/2, 0, half/2, half]);
d.steerAtFullRack_deg = gS.toeDeg([1 3 5]);       % left wheel toe at rack = [-half 0 +half] (NaN = solve failed)
d.steerAtHalfRack_deg = gS.toeDeg([2 4]);
% the whole 5-point left-wheel toe vs rack grid (5 Nov 2026): the 7-DOF builds its per-wheel (Ackermann) steer from it
d.steerToeLeftGrid_deg = gS.toeDeg(:)'; d.steerRackGrid_mm = [-half, -half/2, 0, half/2, half];
d.steerFullLockConverged = all(gS.converged([1 5]));
% relative to rack 0: the left wheel toed IN is the OUTER wheel of the turn,
% toed OUT the inner wheel (2026-10-05 review fix: max|toe| reported the
% INNER wheel, which pro-Ackermann inflates; the hairpin needs the outer)
rel = d.steerAtFullRack_deg([1 3]) - d.steerAtFullRack_deg(2);
d.maxSteerOuter_deg = max(-rel); d.maxSteerInner_deg = max(rel);
d.steerPerRackMm_degPerMm = (d.steerAtFullRack_deg(1) - d.steerAtFullRack_deg(3)) / (2*half);
% rules gate (kinematics-side rules; suite-level checkRules.m adds the rest)
% ---- deformation effects (24 Oct 2026) -----------------------------------
% (a) elastokinematic compliance DERIVED from the links, rod ends, pickup tabs,
%     upright and (front) steering stiffness: structure/linkCompliance.m.
%     Read through car/carCompliance.m by both solvers (model 'derived' |
%     'manual' = hp.compliance | 'rigid').
try
    d.complianceFront = linkCompliance(hpF, dF, car, 'front');
    d.complianceRear  = linkCompliance(hpR, dR, car, 'rear');
catch ME
    warning('carDerive:compliance', 'Link compliance not derived (%s); the solvers fall back to hp.compliance.', ME.message);
end
% (b) the frame twist splits the body roll between the axles: with a finite
%     torsional stiffness the end carrying the softer roll stiffness rolls
%     more than the other (chassisComplianceLLTD gives phi_f / phi_r per unit
%     moment); the body roll the lap sim uses is the CG-weighted roll, so each
%     axle's camber / roll-steer curves are entered at phi * rollFactor.
cc = d.chassisCompliance;
if isfinite(getfield_or(cc, 'Kc_NmPerDeg', inf)) && all(isfield(cc, {'phi_f', 'phi_r', 'a_f'}))
    phiCG = cc.a_f * cc.phi_f + (1 - cc.a_f) * cc.phi_r;
    d.rollFactorFront = cc.phi_f / phiCG; d.rollFactorRear = cc.phi_r / phiCG;
else
    d.rollFactorFront = 1; d.rollFactorRear = 1;
end
d.rules = checkRulesGate(vp, sweepF, sweepR, d.packagingFront);
d.solveTime_s = toc(t0);
d.timestamp = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));

car.derived = d;
memo(key) = d;
try
    if ~exist(cacheDir, 'dir'), mkdir(cacheDir); end
    derived = d;
    save(cacheFile, 'derived');
catch ME
    warning('carDerive:cacheWrite', 'Could not write the kinematics cache (%s).', ME.message);
end
end

function key = carDerivedKey(car)
% everything the kinematic/roll-stiffness derivation depends on
[hpF, hpR] = carHardpoints(car);
k = struct();
k.hpF = hpF; k.hpR = hpR;
k.schema = 'steerGrid-20261105';   % bump when carDerive adds fields (5 Nov 2026: steerToeLeftGrid_deg for the 7-DOF Ackermann)
k.springs = [car.setup.springRateFront_Npmm, car.setup.springRateRear_Npmm, ...
             car.setup.arbFront_NmPerDeg, car.setup.arbRear_NmPerDeg];
k.damper = [car.setup.damper.stroke_mm, car.setup.rideHeightCompressionFrac, car.setup.designWheelTravel_mm];
k.mass = [car.mass.total_kg, car.mass.frontFraction, car.mass.cgHeight_m, ...
          car.mass.unsprungPerCorner_kg, car.mass.unsprungCgHeight_m];
k.tire = car.tires.verticalRate_Npmm;
k.chassis = car.chassis;
% (2026-10-24) the chassis torsional stiffness corrects LLTD_front (chassisComplianceLLTD);
% the sprung-mass front fraction it uses comes from the component table
k.chassisTorsion = getfield_or(getfield_or(car, 'chassis', struct()), 'torsionalStiffness_NmPerDeg', inf);
k.sprungFrontFraction = NaN;
if isscalar(k.chassisTorsion) && isfinite(k.chassisTorsion) && getfield_or(car.mass, 'useComponents', false) && isfield(car.mass, 'components')
    P = massProperties(car);
    k.sprungFrontFraction = 1 - P.sprungCg_mm(1) / (1000 * car.geometry.wheelbase_m);
end
k.theta = [car.sim.kinThetaVec_deg([1 end]) numel(car.sim.kinThetaVec_deg)];
k.steering = car.steering.rackTravel_mm;   % (2026-10-05) the full-lock steer depends on it; it was missing from the key
% the anti-geometry percentages depend on the brake bias, the inboard /
% outboard brake and drive flags and the drive bias (computeAntiGeometry
% reads them from vp) - (2026-10-05 review) they were missing from the key, so
% a brake-bias sweep reused the first bias's anti-dive
k.anti = [car.setup.brakeBiasFront, car.powertrain.rearDriveBias, double(car.brakes.frontInboard), double(car.brakes.rearInboard), double(car.powertrain.rearDriveInboard)];
sc = getfield_or(car.structure, 'compliance', struct());
k.compliance = {getfield_or(sc, 'model', 'derived'), getfield_or(sc, 'linkTube_mm', [15.875 1.245]), getfield_or(sc, 'rodEndStiffness_Npmm', 25000), ...
    getfield_or(sc, 'pickupStiffness_Npmm', 15000), getfield_or(sc, 'uprightStiffness_Npmm', 40000), getfield_or(car.steering, 'stiffness_NmPerDeg', 40), car.tires.qDz1, car.tires.R0};
k.codeVersion = 11;   % 11: derived link / steering compliance + roll split through the frame (24 Oct 2026)   % bump whenever the derivation code changes, so stale cache files are ignored (9: instant-axis roll centre / anti-geometry for inclined axes; 10: chassis torsional compliance in LLTD_front, 24 Oct 2026)
key = structHash(k);
end

function rc = rollCurves(hpF, hpR)
% Paired roll sweep, both axles, expressed against |body roll| with the
% wheel in bump as the OUTER wheel (the side the body rolls toward -
% runLateralGSweep.m's convention). The two roll directions are mirror
% images, so they are folded onto |roll| by averaging.
th = linspace(-8, 8, 25);   % ~ +-3.7 deg of body roll on the v6 geometry
rc = struct();
for ax = {'F', 'R'}
    if strcmp(ax{1}, 'F'), hp = hpF; else, hp = hpR; end
    sw = runRollSweep(hp, th, 0);
    ok = sw.converged;
    roll = sw.rollDeg(ok);
    gL = sw.camberGroundL(ok); gR = sw.camberGroundR(ok);
    tL = sw.toeL(ok);          tR = sw.toeR(ok);
    outerIsL = sw.travelL(ok) >= sw.travelR(ok);
    cO = gL; cO(~outerIsL) = gR(~outerIsL);   cI = gR; cI(~outerIsL) = gL(~outerIsL);
    tO = tL; tO(~outerIsL) = tR(~outerIsL);   tI = tR; tI(~outerIsL) = tL(~outerIsL);
    tbl = [abs(roll(:)), cO(:), cI(:), tO(:), tI(:), sw.rcHeight(ok)'];
    [u, ~, g] = unique(round(tbl(:, 1), 6));
    m = zeros(numel(u), 5);
    for c = 2:6, m(:, c-1) = accumarray(g, tbl(:, c), [], @mean); end
    rc.(['roll' ax{1}]) = u(:)';
    rc.(['camberOuter' ax{1}]) = m(:, 1)';   % SAE per-wheel sign, camber to the (rolled) ground
    rc.(['camberInner' ax{1}]) = m(:, 2)';
    rc.(['toeOuter' ax{1}])    = m(:, 3)';
    rc.(['toeInner' ax{1}])    = m(:, 4)';
    rc.(['rcHeight' ax{1} '_mm']) = m(:, 5)';
end
end

function c = curvesOf(sw)
ok = sw.converged;
c = struct('travel_mm', sw.wheelTravel(ok), 'camber_deg', sw.camberDeg(ok), 'toe_deg', sw.toeDeg(ok), ...
    'caster_deg', sw.casterDeg(ok), 'kpi_deg', sw.kpiDeg(ok), 'rcHeight_mm', sw.rcHeight(ok), ...
    'damperLength_mm', sw.damperLength(ok), 'motionRatio', sw.motionRatio(ok), 'thetaL', sw.thetaL(ok));
end
