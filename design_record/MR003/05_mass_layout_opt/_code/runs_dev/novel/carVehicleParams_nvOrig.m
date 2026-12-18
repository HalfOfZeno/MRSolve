function p = carVehicleParams_nvOrig(car)
%CARVEHICLEPARAMS Legacy "p" view (top-level vehicle fields) of a car for
% the lap-sim code, in SI. Suspension-derived numbers (LLTD_front, roll
% centre heights, roll gradient, roll-camber coefficients) come from
% carDerive.m - the kinematics of THIS car's hardpoints - never typed in.
car = carDerive(car);
d = car.derived; g = car.geometry; m = car.mass; s = car.setup; b = car.brakes;
p = struct();
p.mass_car    = m.car_kg;
p.mass_driver = m.driver_kg;
p.mass_total  = m.car_kg + m.driver_kg;
p.weight_dist_front = m.frontFraction;
p.cg_height   = m.cgHeight_m;
p.yaw_inertia = m.Izz_kgm2;
p.roll_inertia  = m.Ixx_kgm2;
p.pitch_inertia = m.Iyy_kgm2;
p.unsprung_mass_per_corner = m.unsprungPerCorner_kg;
p.unsprung_cg_height_m     = m.unsprungCgHeight_m;
if d.motionRatioValid
    p.LLTD_front = d.LLTD_front;
    p.roll_gradient_deg_per_g = d.rollGradient_degPerG;
else
    warning('carVehicleParams:invalidMotionRatio', ...
        'Damper extends in bump on this hardpoint set: LLTD_front and roll gradient fall back to 0.50 / 1.0 deg/g placeholders.');
    p.LLTD_front = 0.50;
    p.roll_gradient_deg_per_g = 1.0;
end
p.roll_center_height_front_m = d.rcHeightFront_m;
p.roll_center_height_rear_m  = d.rcHeightRear_m;
p.roll_camber_coeff_front = d.rollCamberCoeffFront;
p.roll_camber_coeff_rear  = d.rollCamberCoeffRear;
% Phase 2: the full kinematic roll curves (camber-to-ground of the outer /
% inner wheel, toe, paired RC height vs |body roll|) - consumed by
% tires/camber_toward_turn.m and vd/four_corner_loads.m when
% p.kin.useRollCurves is true (build_vehicle switches it off if any of the
% scalar stand-ins above is overridden by hand)
[cF, cR] = carCompliance(car);   % derived from the structure by default (24 Oct 2026)
if isfield(d, 'rollCurves')
    rc = d.rollCurves;
    p.kin = struct('useRollCurves', true, ...
        'rollF', rc.rollF, 'camberOuterF', rc.camberOuterF, 'camberInnerF', rc.camberInnerF, ...
        'toeOuterF', rc.toeOuterF, 'toeInnerF', rc.toeInnerF, 'rcHeightF_m', rc.rcHeightF_mm / 1000, ...
        'rollR', rc.rollR, 'camberOuterR', rc.camberOuterR, 'camberInnerR', rc.camberInnerR, ...
        'toeOuterR', rc.toeOuterR, 'toeInnerR', rc.toeInnerR, 'rcHeightR_m', rc.rcHeightR_mm / 1000, ...
        'antiDiveFront', d.antiDiveFront_pct / 100, 'antiSquatRear', d.antiSquatRear_pct / 100, ...
        'antiLiftRear', d.antiLiftRear_pct / 100, 'travel', d.travelCurves, ...
        'wheelRateF_Npmm', d.wheelRateFront_Npmm, 'wheelRateR_Npmm', d.wheelRateRear_Npmm, ...
        'tyreRate_Npmm', getfield_or(car.tires, 'verticalRate_Npmm', Inf), ...   % (16 Nov 2026) ride height = suspension + tyre (aero_converged)
        'compCamberPerFyF', cF.camberPerFy, 'compCamberPerFyR', cR.camberPerFy, ...
        'rollFactorFront', getfield_or(d, 'rollFactorFront', 1), 'rollFactorRear', getfield_or(d, 'rollFactorRear', 1));   % (24 Oct 2026) carCompliance + frame roll split
    % wheel rates, travel curves and compliance feed tires/camber_to_ground.m
    % (aero heave, braking / traction pitch and compliance camber, 8 Oct 2026)
end
p.wheelbase   = g.wheelbase_m;
p.track_front = g.trackFront_m;
p.track_rear  = g.trackRear_m;
p.wheel_radius = g.wheelRadius_m;
p.wheel_inertia_kgm2       = m.wheelInertia_kgm2;
p.rolling_resistance_coeff = car.tires.rollingResistanceCoeff;
p.drive_layout = car.powertrain.driveLayout;
p.brake_bias_front        = s.brakeBiasFront;
p.brake_pedal_force_max_N = b.pedalForceMax_N;
p.brake_pedal_ratio       = b.pedalRatio;
p.brake_MC_bore_in        = b.MCBore_in;
p.brake_pad_mu            = b.padMu;
p.brake_rotor_diam_in     = b.rotorDiam_in;
p.brake_rotor_eff_radius_frac = b.rotorEffRadiusFrac;
p.brake_MC_layout         = b.MCLayout;
p.brake_balance_bar_front = b.balanceBarFront;
p.static_camber_front_deg = s.staticCamberFront_deg;
p.static_camber_rear_deg  = s.staticCamberRear_deg;
p.tire_section_width_m      = g.tireSectionWidth_m;
p.overall_width_allowance_m = g.overallWidthAllowance_m;
p.overall_width_m           = g.overallWidth_m;
end
