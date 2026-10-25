function car = carMR001(opts)
%CARMR001 The MR001 iteration: Midnight Racing's from-scratch car (25 Oct 2026).
%
%   car = carMR001()                          seed + every ledger value
%   car = carMR001(struct('applyLedger', false))   the bare seed
%
% MR001 discards every earlier suspension geometry (v6, the "fresh" 24 Oct
% design, the 2026-09 placeholders). What it keeps from carDefault is the
% STRUCTURE of the car struct and the suite's solver defaults, so every
% solver runs; what it owns is
%   - the geometry INPUTS as inputs (wheelbase, tracks, wheel radius ...),
%     no longer derived from a hardpoint set;
%   - a generic seed geometry (car/mr001/mr001Seed.m) at those inputs, so
%     the car assembles - it is NOT a design; the hardpoints are produced
%     by optimizeCorner (ranked, seed 'generic') / optimizeEverything once
%     the inputs are confirmed;
%   - the confirmation ledger (reports/MR001/ledger.json; mr001Ledger,
%     mr001Confirm, mr001Status): every input parameter starts
%     UNCONFIRMED and is walked through one by one; confirmed values are
%     applied here on top of the seed, so this function always returns
%     the current state of the iteration.
%
% Workflow
%   mr001Status                       what is open, in walk order
%   mr001Confirm('geometry.wheelbase_m', 1.535, 'team decision')
%   mr001Confirm('mass.components(2).mass_kg', 57.3, 'weighed 2026-10-30')
%   car = carMR001();  a = runAllEvents(car);          % any solver, as usual
%   [car, R] = optimizeEverything(car, ...)            % design the outputs
%
% The compliance model is 'derived' (structure/linkCompliance.m) because
% the seed's wishbones have a sane apex angle; the solvers therefore see
% the toe / camber the links give under load from day one.

if nargin < 1 || isempty(opts), opts = struct(); end
applyLedger = getfield_or(opts, 'applyLedger', true);

car = carDefault();                                  % structure + solver defaults only
car.meta = struct('name', 'MR001', 'iteration', 'MR001', ...
                  'suiteVersion', car.meta.suiteVersion, ...
                  'hardpointSet', 'MR001 generic seed - not a design (25 Oct 2026)', ...
                  'ledgerFile', mr001Ledger('file'));

%% Identity (strings the ledger tracks; confirm with mr001Confirm) ----------
car.tires.identity              = 'UNCONFIRMED - Hoosier-class 10 in slick assumed (tires/tire_params_prior.m)';
car.powertrain.engine.identity  = 'UNCONFIRMED - Honda CBR600RR 2006 (PC37) assumed';
car.powertrain.engine.dynoCsv   = 'powertrain/engine/cbr600rr_dyno.csv (unrestricted, 2006 bike, Akrapovic SuperFlow)';

%% Geometry INPUTS (were derived from the v6 hardpoints; now inputs) ---------
car.geometry.wheelbase_m  = 1.535;    % UNCONFIRMED (V.1.2 >= 1.525 m)
car.geometry.trackFront_m = 1.220;    % UNCONFIRMED
car.geometry.trackRear_m  = 1.180;    % UNCONFIRMED (V.1.3.2 >= 75 % of the larger track)
% the tyre as catalogued (ledger rows; the loaded radius is DERIVED below)
car.tires.unloadedDiameter_mm = 2 * 0.2286 * 1000;   % UNCONFIRMED until the tyre is chosen
car.tires.treadWidth_mm       = 190;
car.tires.rimWidth_in         = 8;
car.tires.mass_kg             = 4.5;
car.geometry.tireSectionWidth_m    = 0.190;    % UNCONFIRMED
car.geometry.rimRadius_m           = 0.127;    % 10 in wheel - UNCONFIRMED
car.geometry.wheelRadius_m         = loadedRadius(car);   % DERIVED: unloaded radius - static deflection on the tyre's vertical rate
car.geometry.overallWidthAllowance_m = car.geometry.tireSectionWidth_m + 0.02;
car.geometry.overallWidth_m = max(car.geometry.trackFront_m, car.geometry.trackRear_m) + car.geometry.overallWidthAllowance_m;
car.sim.racingLine.margin_m = 0.3 + car.geometry.overallWidth_m / 2;

%% Chassis envelope: DERIVED from the rules + ergonomics (25 Oct 2026) -------
% The frame does not exist; these are the planes the suspension pickups are
% designed against, and the frame is then drawn through the pickups.
%   cockpit side rails: T.1.2 internal cross-section template 350 mm wide must
%   pass to 100 mm behind the pedal face -> inner tube faces >= +-175; 25.4 mm
%   tube -> centreline >= +-188; +12 mm margin -> 200 (front pickups: 200 + standoff)
%   engine-bay side rails: CBR600RR with covers ~500 mm wide + 20 mm clearance
%   + half a tube -> 280 (rear pickups)
%   pedal face ~ +100 mm behind the front axle with the pedals forward (feet
%   ahead of the Front Hoop, T.1.3.2); hip centre >= 915 mm behind it for the
%   95th-percentile template (F.5.6.6) -> ~1015; the REACH is sized for the
%   5th-percentile driver (team decision 25 Oct 2026): ~380 mm along the seat
%   incline -> wheel ~635 (pedal box adjustable 0..+120 so the small driver
%   reaches the pedals); Front Hoop ~100 mm ahead of the wheel rim face
%   (635 - 127 - 100 ~ 410; F.5.7.5 allows 250); seat back at the hip circle
%   (r 100) -> Main Hoop ~1120; engine bay 1120 .. rear bulkhead near the axle.
car.chassis.sideHalfWidth_mm     = 200;    % cockpit side rails (front pickups)
car.chassis.sideHalfWidthRear_mm = 280;    % engine-bay side rails (rear pickups)
car.chassis.frontHoopX_mm        = 410;
car.chassis.mainHoopX_mm         = 1120;
car.steering.wheelCentre_mm      = [635 0 620];
car.chassis.torsionalStiffness_NmPerDeg = inf;   % output of the 'chassis' stage (marginal returns); set a measured value once the frame is tested
%% Design targets for an aero car (25 Oct 2026) ------------------------------
car.design.rideFreqTarget_Hz = [3.0 3.2];  % aero platform: FSAE aero cars 2.8-3.5 Hz; rear 5-10 % above the front for flat ride (Smith ch. 4; Milliken 16)
car.design.apexAngleRange_deg = [55 70];   % wishbone stiffness: the 24 Oct compliance finding (narrow apex -> huge leg loads) pushes to the upper band

%% Seed geometry (NOT a design) ------------------------------------------
car.design.rearBumpSteerFirst = true;
car = mr001PlaceWheels(car);
[car.geometry.hpFront, car.geometry.hpRear] = mr001Seed(car);
car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
car.structure.compliance.model = 'derived';

car = carRederiveTotals(car);

%% Ledger: confirmed / candidate values win over everything above ----------
if applyLedger
    car = mr001Ledger('apply', car);
    car.geometry.wheelRadius_m = loadedRadius(car);
    car = mr001PlaceWheels(car);
    % a confirmed geometry input moves the seed with it (the seed is a
    % function of the inputs); a designed geometry is stored by the
    % optimizer in reports/MR001 and loaded from there, not from the ledger
    [car.geometry.hpFront, car.geometry.hpRear] = mr001Seed(car);
    car.geometry.wheelbaseBallJoint_mm = car.geometry.hpRear.lower.ballJoint0(1) - car.geometry.hpFront.lower.ballJoint0(1);
    car.geometry.overallWidthAllowance_m = car.geometry.tireSectionWidth_m + 0.02;
    car.geometry.overallWidth_m = max(car.geometry.trackFront_m, car.geometry.trackRear_m) + car.geometry.overallWidthAllowance_m;
    car.sim.racingLine.margin_m = 0.3 + car.geometry.overallWidth_m / 2;
    car = carRederiveTotals(car);
    % a DESIGNED geometry (saved by the optimizer runs in reports/MR001 as
    % MR001_geometry.mat: hpFront, hpRear, label) replaces the seed
    gf = fullfile(fileparts(car.meta.ledgerFile), 'MR001_geometry.mat');
    if isfile(gf)
        D = load(gf);
        car.geometry.hpFront = D.hpFront; car.geometry.hpRear = D.hpRear;
        car.meta.hardpointSet = getfield_or(D, 'label', 'MR001 designed geometry');
        car.geometry.wheelbaseBallJoint_mm = D.hpRear.lower.ballJoint0(1) - D.hpFront.lower.ballJoint0(1);
    end
end
end

function r = loadedRadius(car)
% Loaded (rolling) radius from the tyre's catalogue diameter, its vertical
% rate and the mean static corner load: r = D/2 - Fz / k_t. A bias slick
% deflects ~5 mm at an FSAE corner load (Hoosier spring-rate data ~130-150
% N/mm at 14-18 psi); the kinematics, gearing and brake torque all use this
% radius, the aero model the unloaded one is close enough to.
Fz = car.mass.total_kg * 9.81 / 4;
kt = getfield_or(car.tires, 'verticalRate_Npmm', 140) * 1000;    % N/m
r = car.tires.unloadedDiameter_mm / 2000 - Fz / kt;
end
