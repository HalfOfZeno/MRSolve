function bp = aeroBodyDefaults(car, o)
%AEROBODYDEFAULTS Inputs of aeroBodyDrag for MR003 (21 Nov 2026). Every number: source or ASSUMPTION.
%   bp = aeroBodyDefaults(car)        bp = aeroBodyDefaults(car, overrides)   (overrides: any field below; .pods replaces)
% Areas measured on the bodywork r0 CAD (/mnt/user-data/outputs/MR003_bodywork_r0, breps of 20 Nov 2026; projected on
% the Y-Z plane, union of the tessellated faces):
%   body (NOSE_CONE + FRONT_HATCH + COCKPIT_SURROUND + ROCKER_COVERs) 0.327 m^2, centroid Z 0.391 m
%   SIDEPOD_L 0.122 m^2, SIDEPOD_R 0.126 m^2 (Y 237-600, Z 44-400), centroid Z 0.220 m
% Drag coefficients:
%   Cd_wheel 0.58   isolated rotating wheel in ground contact on D x W (Fackrell & Harvey 1975, as quoted in race-car
%                   aerodynamics texts; open-wheel cars: wheels 35-50 % of the drag, Dominy)  [literature value, quoted]
%   kShieldFront 1.0, kShieldRear 0.85  rear tyres partly behind the sidepods (sidepod |Y| 600 vs tyre 485-725): ASSUMPTION
%   Cd_body 0.40    open-cockpit fuselage with a blunt engine-bay base on its frontal area: ASSUMPTION within Hoerner's
%                   range for blunt-based bodies (forebody 0.05-0.1 + base 0.15-0.25 + open cockpit 0.1)
%   Cd_pod 0.20     rounded sidepod beside the body (interference included): ASSUMPTION
%   Cd_helmet 0.45  sphere, subcritical Re ~ 2e5 (Hoerner ch. 3: 0.47); helmet frontal 0.060 m^2 (0.24 x 0.28 m ellipse;
%                   the 95th-percentile template head of the CAD, r 150 mm, is 0.071 and fully exposed)
%   Cd_tube 1.2     circular cylinder, subcritical Re 1-4e4 (Hoerner ch. 3), cross-flow principle sin^3 for yawed links
%   A_hoop 0.037    main hoop above the cockpit rim Z 728: 2 x 0.58 m legs + 0.29 m top, 25.4 mm (skeleton MH_CORNER Z 1307,
%                   +-143) + 2 braces 0.7 m x 25.4 mm x sin^3(50 deg) = 0.016: total 0.053 m^2 (braces ASSUMED 50 deg)
%   tubes: wishbones 19.05, tie / toe rods 15.88, pushrods 19.05, driveshaft (with boots) 30 mm: ASSUMPTION (typical FS)
%   CdA_rear 0.03   plenum / exhaust / rear frame outside the body silhouette: ASSUMPTION
%   kInterference 0.05  Hoerner junction / gap allowance: ASSUMPTION
%   ClA_body 0      the body's own lift is not modelled (small; nose and pods in ground proximity): ASSUMPTION
if nargin < 2 || isempty(o), o = struct(); end
g = car.geometry;
bp = struct();
bp.wheelRadius_m = 0.2615;                      % car.tires.unloadedDiameter_mm / 2 (523 / 2)
if isfield(car, 'tires') && isfield(car.tires, 'unloadedDiameter_mm'), bp.wheelRadius_m = car.tires.unloadedDiameter_mm / 2000; end
bp.Cd_wheel = 0.58; bp.kShieldFront = 1.0; bp.kShieldRear = 0.85;
bp.Cd_body = 0.40; bp.A_body_m2 = 0.327; bp.z_body_m = 0.391;
bp.Cd_pod = 0.20;
bp.pods = struct('name', {'L', 'R'}, 'A_front_m2', {0.122, 0.126}, 'A_inlet_m2', {0, 0}, 'z_m', {0.220, 0.220});
bp.Cd_helmet = 0.45; bp.A_helmet_m2 = 0.060; bp.z_helmet_m = 0.916;
bp.Cd_tube = 1.2; bp.A_hoop_m2 = 0.053; bp.z_hoop_m = 1.00;
bp.d_arm_m = 0.01905; bp.d_tie_m = 0.01588; bp.d_push_m = 0.01905; bp.d_shaft_m = 0.030;
bp.yBody_m = [0.326 0.300];                     % body / rear-frame side at the axles (CAD body |Y| 326; rear frame CU / PB |Y| 255 + tabs)
bp.yTyreIn_m = [g.trackFront_m / 2 - g.tireSectionWidth_m / 2, g.trackRear_m / 2 - g.tireSectionWidth_m / 2];
bp.CdA_rear_m2 = 0.03; bp.z_rear_m = 0.55;
bp.kInterference = 0.05;
bp.ClA_body_m2 = 0; bp.x_bodyLift_m = 0.6;
f = fieldnames(o); for k = 1:numel(f), bp.(f{k}) = o.(f{k}); end
end
