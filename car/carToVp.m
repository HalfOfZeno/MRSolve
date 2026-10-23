function vp = carToVp(car)
%CARTOVP Legacy "vp" view of a car struct for the kinematics code
% (metrics/*, reports/*, opt/*), in the units that code expects (mm, N/mm,
% N*m/deg). vehicleParams() with no car returns carToVp(carDefault()).
g = car.geometry; m = car.mass; s = car.setup; d = s.damper;
vp = struct();
vp.wheelbase          = g.wheelbase_m  * 1000;
vp.trackFront         = g.trackFront_m * 1000;
vp.trackRear          = g.trackRear_m  * 1000;
vp.overallWidthMm     = g.overallWidth_m * 1000;   % hairpin steer requirement (rules/hairpinSteerNeed.m)
vp.wheelbaseBallJoint = g.wheelbaseBallJoint_mm;
vp.cgHeight            = m.cgHeight_m * 1000;
vp.frontWeightFraction = m.frontFraction;
vp.frontBrakeBias      = s.brakeBiasFront;
vp.rearDriveBias       = car.powertrain.rearDriveBias;
vp.frontBrakesInboard  = car.brakes.frontInboard;
vp.rearBrakesInboard   = car.brakes.rearInboard;
vp.rearDriveInboard    = car.powertrain.rearDriveInboard;
vp.totalMass             = m.total_kg;
vp.unsprungMassPerCorner = m.unsprungPerCorner_kg;
vp.unsprungCgHeightMm    = m.unsprungCgHeight_m * 1000;
vp.tireVerticalRate      = car.tires.verticalRate_Npmm;
vp.springRateFront   = s.springRateFront_Npmm;
vp.springRateRear    = s.springRateRear_Npmm;
vp.arbStiffnessFront = s.arbFront_NmPerDeg;
vp.arbStiffnessRear  = s.arbRear_NmPerDeg;
vp.exampleLatAccelG  = car.ref.latAccel_g;
vp.damperModel            = d.model;
vp.damperValveSpec        = d.valveSpec;
vp.damperValveSpecOptions = d.valveSpecOptions;
vp.damperLSClickOptions   = d.LSClickOptions;
vp.damperHSTurnOptions    = d.HSTurnOptions;
vp.damperLSClicksFromClosed = d.LSClicksFromClosed;
vp.damperHSTurnsFromOpen    = d.HSTurnsFromOpen;
vp.damperLengthExtendedMm   = d.lengthExtended_mm;
vp.damperLengthCompressedMm = d.lengthCompressed_mm;
vp.damperWeightG            = d.weight_g;
vp.damperBearingIdMm        = d.bearingId_mm;
vp.damperBearingWidthMm     = d.bearingWidth_mm;
vp.damperBearingOdMm        = d.bearingOd_mm;
vp.shockStrokeMax           = d.stroke_mm;
vp.shockRideHeightCompressionFrac = s.rideHeightCompressionFrac;
vp.designWheelTravelMm      = s.designWheelTravel_mm;
vp.exampleWheelVelocityMmPerS = car.ref.wheelVelocity_mmps;
vp.damperDynoDataPath       = d.dynoDataPath;
vp.tireMuyAssumed = car.tires.muyAssumed;
vp.cvMaxAngleDeg  = car.chassis.cvMaxAngle_deg;
vp.steerOuterDegPerG    = car.steering.steerOuterDegPerG;
vp.steeringRackModel    = car.steering.rackModel;
vp.steeringRackTravelMm = car.steering.rackTravel_mm;
vp.chassisFrontHoopX      = car.chassis.frontHoopX_mm;
vp.chassisMainHoopX       = car.chassis.mainHoopX_mm;
vp.chassisSideHalfWidth   = car.chassis.sideHalfWidth_mm;
vp.chassisSideWallDepthMm = car.chassis.sideWallDepth_mm;
vp.chassisLowerSISHeightMm = car.chassis.lowerSISHeight_mm;
% design limits and envelope for the geometry optimizers (8 Oct 2026)
dz = getfield_or(car, 'design', struct()); ch = car.chassis;
vp.sisHeightMm           = getfield_or(ch, 'sisHeight_mm', 345);
vp.pickupStandoffMm      = getfield_or(ch, 'pickupStandoff_mm', [15 40]);
vp.apexAngleRangeDeg     = getfield_or(dz, 'apexAngleRange_deg', [50 65]);
vp.maxPivotInclinationDeg = getfield_or(dz, 'maxPivotInclination_deg', 15);
vp.kingpinLengthMinMm    = getfield_or(dz, 'kingpinLengthMin_mm', 150);
vp.maxHeaveCamberDeg     = getfield_or(dz, 'maxHeaveCamber_deg', 1.0);
vp.minGroundClearanceMm  = getfield_or(dz, 'minGroundClearance_mm', 25);
vp.tyreClearanceMm       = getfield_or(dz, 'tyreClearance_mm', 5);
vp.travelDesignMm        = getfield_or(dz, 'travelDesign_mm', [-30 30]);
vp.rideFreqTargetHz      = getfield_or(dz, 'rideFreqTarget_Hz', [2.5 2.8]);
vp.rollGradientTargetDegPerG = getfield_or(dz, 'rollGradientTarget_degPerG', 0.8);
vp.rimRadiusMm           = 1000 * getfield_or(g, 'rimRadius_m', 0.127);
vp.tyreRadiusMm          = 1000 * g.wheelRadius_m;
vp.tyreWidthMm           = 1000 * g.tireSectionWidth_m;
vp.staticCamberDeg       = [car.setup.staticCamberFront_deg, car.setup.staticCamberRear_deg];
vp.springCatalogLbIn     = car.setup.springCatalog_lbin;
vp.massKg                = car.mass.total_kg;
vp.g                     = 9.81;
end
