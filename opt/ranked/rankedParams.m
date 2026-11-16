function rp = rankedParams(car, axle)
%RANKEDPARAMS The vehicle-level inputs of the ranked (lexicographic) corner
% optimizer, in the names of the rebuilt FSAE_Suspension_Sim it was ported
% from (29 Sep 2026), all taken from the suite's one car struct. Units mm,
% kg, N, deg; origin at the front-axle midpoint on the ground, X rearward,
% Y left, Z up; left corners.
%   rankedParams(car, 'rear') uses car.chassis.sideHalfWidthRear_mm (the
%   engine-bay side rails, wider than the cockpit's) for the frame side when
%   that field exists (25 Oct 2026, MR001); the default is the cockpit value.
vp = carToVp(car);
if nargin >= 2 && strcmpi(axle, 'rear') && isfield(car.chassis, 'sideHalfWidthRear_mm') && ~isempty(car.chassis.sideHalfWidthRear_mm)
    vp.chassisSideHalfWidth = car.chassis.sideHalfWidthRear_mm;
end
rp.wheelbase  = vp.wheelbase;
rp.trackFront = vp.trackFront;
rp.trackRear  = vp.trackRear;
rp.mass                = vp.massKg;
rp.frontWeightFraction = vp.frontWeightFraction;
rp.cgHeight            = vp.cgHeight;
rp.unsprungMassCorner  = vp.unsprungMassPerCorner;
rp.frontBrakeBias      = vp.frontBrakeBias;
rp.tyreRadius = vp.tyreRadiusMm;
rp.tyreWidth  = vp.tyreWidthMm;
% 16 Nov 2026: the upright-in-rim rows (evaluateCornerR: ball joints / tie-rod outer <= rimRadius - 20 radially) use the
% wheel's INNER clearance radius when the car carries it, car.geometry.rimInnerRadius_m (Keizer 13" FSAE Slepen inner
% half: 'BRAKE CLEARANCE' diameter 12.520 in = 318.0 mm on its dimension sheets), else the bead-seat radius
rp.rimRadius  = 1000 * getfield_or(car.geometry, 'rimInnerRadius_m', vp.rimRadiusMm / 1000);
% 16 Nov 2026: how far inboard of the tyre centreline the upright points (UBJ, LBJ, tie-rod / toe-link outer) must sit,
% mm: 20 by default; with a brake package, chassis/upright/brakeStack's -uprightAxialMax (the rotor + caliper of the
% rim-offset-agnostic upright: 65.6 for the Keizer 13" inner >= outer half set, GP200 + Wilwood 160-1602)
rp.uprightAxialMin = getfield_or(car.geometry, 'uprightAxialMin_mm', 20);
rp.uprightRadiusMin = getfield_or(car.geometry, 'uprightRadiusMin_mm', 0);   % 17 Nov 2026: hub / bearing / CV housing
rp.tieRodAngleMax = getfield_or(car.steering, 'tieRodAngleMax_deg', inf);       % 17 Nov 2026: rack spec (NARRco: 10 deg)
rp.staticCamber = vp.staticCamberDeg;
rp.damperLengthExtended = vp.damperLengthExtendedMm;
rp.damperStroke         = vp.shockStrokeMax;
rp.damperRideFraction   = vp.shockRideHeightCompressionFrac;
rp.springRatesLbIn      = vp.springCatalogLbIn;
rp.targetRideFreqHz     = vp.rideFreqTargetHz;
% car.design.wheelRateTarget_Npmm [F R] (5 Nov 2026, MR002F): the actuation stage designs the motion ratio for THESE wheel
% rates (springSetupR) instead of the ride-frequency target - e.g. the QSS-validated MR002E setup's rates
rp.targetWheelRate      = getfield_or(getfield_or(car, 'design', struct()), 'wheelRateTarget_Npmm', []);
rp.rollGradientTarget   = vp.rollGradientTargetDegPerG;
rp.rackTravel = vp.steeringRackTravelMm;
rp.rackXRange = getfield_or(car.steering, 'rackXRange_mm', []);   % [] = the optimizer's default box (25 Oct 2026)
rp.actuationBox = [];
if nargin >= 2
    if strcmpi(axle, 'rear'), rp.actuationBox = getfield_or(car.chassis, 'actuationBoxRear_mm', []);
    else, rp.actuationBox = getfield_or(car.chassis, 'actuationBoxFront_mm', []); end
    rp.actuationPointZ = getfield_or(car.chassis, ternaryRP(strcmpi(axle, 'rear'), 'actuationPointZRear_mm', 'actuationPointZFront_mm'), []);
    % actuation packaging (4 Nov 2026): rocker lever cap, keep-out boxes, rack cylinder (evaluateActuationR)
    ak = getfield_or(car.chassis, ternaryRP(strcmpi(axle, 'rear'), 'actuationKeepOutRear', 'actuationKeepOutFront'), []);
    if isstruct(ak), fn = fieldnames(ak); for k = 1:numel(fn), rp.(fn{k}) = ak.(fn{k}); end, end
    % 4 Nov 2026 (MR004): the front lower front-leg pickup stands ON its post, at or above the lower FBHS rail
    % (evaluateCornerR) - car.chassis.lowerMfFloorLineFront_mm = [xA zA xB zB], the rail centreline in side view
    if ~strcmpi(axle, 'rear'), rp.lowerMfFloorLine = getfield_or(car.chassis, 'lowerMfFloorLineFront_mm', []); end
end
% per-point boxes (26 Oct 2026, MR002): car.chassis.cornerBoxFront_mm /
% cornerBoxRear_mm, a struct whose fields upper_mf, upper_mr, lower_mf,
% lower_mr, upper_bj, lower_bj, tie_outer, tie_inner carry a 2x3 [lo; hi]
% (mm, left corner) that REPLACES that point's default box - a pickup fixed
% to a frame node (lo == hi in X and Y, Z free in the side-structure band)
rp.maxToeLinkRatio = getfield_or(car.design, 'maxToeLinkRatio', inf);   % N per N of lateral tyre force; inf = unpriced (2 Nov 2026)
% buckling-derived cap (2 Nov 2026, MR003): car.design.toeLinkCap = struct with
% the link tube (car.structure.compliance.linkTube_mm), 4130 E / yield and the
% safety factor / buckling K of structureDefaults, and the axle's peak tyre Fy
% from structure/loadCases (carMR003 fills it once)
tl = getfield_or(car.design, 'toeLinkCap', []);
if isstruct(tl) && isfield(tl, 'FyMax_N')
    if nargin >= 2 && strcmpi(axle, 'rear'), fy = tl.FyMax_N(2); else, fy = tl.FyMax_N(1); end
    rp.toeLinkCap = struct('E', tl.E, 'I', tl.I, 'A', tl.A, 'Sy', tl.Sy, 'SF', tl.SF, 'K', tl.K, 'FyMax', fy);
end
rp.cornerBox = struct();
if nargin >= 2
    if strcmpi(axle, 'rear'), rp.cornerBox = getfield_or(car.chassis, 'cornerBoxRear_mm', struct());
    else, rp.cornerBox = getfield_or(car.chassis, 'cornerBoxFront_mm', struct()); end
end
rp.toeLinkPost = [];    % 5 Nov 2026 (MR002F review): car.chassis.toeLinkPostRear, the toe-link post on the lower rail (evaluateCornerR)
if nargin >= 2 && strcmpi(axle, 'rear'), rp.toeLinkPost = getfield_or(car.chassis, 'toeLinkPostRear', []); end
rp.hoopCoupling = [];   % MR006 (5 Nov 2026): car.chassis.hoopCouplingFront / hoopCouplingRear, see evaluateCornerR
if nargin >= 2
    if strcmpi(axle, 'rear'), rp.hoopCoupling = getfield_or(car.chassis, 'hoopCouplingRear', []);
    else, rp.hoopCoupling = getfield_or(car.chassis, 'hoopCouplingFront', []); end
end
% 5 Nov 2026 (MR002F, team): cranked REAR wishbone legs on the front corner - the leg is offset this far (mm) away from
% the tyre where it passes the inner wheel at lock; kinematics unchanged (BJ-to-pickup axis), see evaluateCornerR
rp.rearLegBend = 0;
if nargin >= 2 && ~strcmpi(axle, 'rear'), rp.rearLegBend = getfield_or(car.chassis, 'rearLegBendFront_mm', 0); end
rp.travelDesign    = vp.travelDesignMm;
rp.minUsableTravel = 50;                                   % V.3.1.1
rp.minGroundClearance = vp.minGroundClearanceMm;           % V.1.4.1 screen
rp.maxHeaveCamber  = vp.maxHeaveCamberDeg;
rp.frontHoopX       = vp.chassisFrontHoopX;
rp.mainHoopX        = vp.chassisMainHoopX;
rp.chassisHalfWidth = vp.chassisSideHalfWidth;
rp.pickupStandoff   = vp.pickupStandoffMm;
rp.sisFloorHeight   = vp.chassisLowerSISHeightMm;
rp.sisHeight        = vp.sisHeightMm;
rp.tyreClearance    = vp.tyreClearanceMm;
rp.apexAngleRange   = vp.apexAngleRangeDeg;
rp.maxPivotInclination = vp.maxPivotInclinationDeg;
rp.kingpinLengthMin = vp.kingpinLengthMinMm;
rp.hairpinOuterSteer = hairpinSteerNeed(vp.wheelbase, vp.trackFront, vp.overallWidthMm);   % outer wheel at full lock (D.11.1.1.d)
rp.rackAheadOfFrontHoop = getfield_or(car.steering, 'rackAheadOfFrontHoop', true);         % packaging: the rack (tie-rod inner) ahead of the front hoop
rp.g = 9.81;
end

function v = ternaryRP(c, a, b)
if c, v = a; else, v = b; end
end
