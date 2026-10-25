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
rp.rimRadius  = vp.rimRadiusMm;
rp.staticCamber = vp.staticCamberDeg;
rp.damperLengthExtended = vp.damperLengthExtendedMm;
rp.damperStroke         = vp.shockStrokeMax;
rp.damperRideFraction   = vp.shockRideHeightCompressionFrac;
rp.springRatesLbIn      = vp.springCatalogLbIn;
rp.targetRideFreqHz     = vp.rideFreqTargetHz;
rp.rollGradientTarget   = vp.rollGradientTargetDegPerG;
rp.rackTravel = vp.steeringRackTravelMm;
rp.rackXRange = getfield_or(car.steering, 'rackXRange_mm', []);   % [] = the optimizer's default box (25 Oct 2026)
rp.actuationBox = [];
if nargin >= 2
    if strcmpi(axle, 'rear'), rp.actuationBox = getfield_or(car.chassis, 'actuationBoxRear_mm', []);
    else, rp.actuationBox = getfield_or(car.chassis, 'actuationBoxFront_mm', []); end
end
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
