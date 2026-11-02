function car = carMR002()
%CARMR002 MR002 = MR001 (same confirmed inputs, ledger, setup candidates)
% with the frame-driven pickup constraints the CAD iteration set on 26 Oct
% 2026, and the MR002 designed geometry (reports/MR002/MR002_geometry.mat)
% when it exists. Chassis frame: origin under the front axle, X aft, Y left.
%   A. front upper wishbone REAR leg on the front hoop at the upper-SIS node
%      (X 416, |Y| 212.5, Z in the SIS band 339..394)
%   B. front lower wishbone REAR leg at the front-hoop base (X 416, |Y| 212.5,
%      Z 83..110; lowest pickup above 82.7)
%   C. rear upper wishbone FRONT leg on the main hoop at the upper-SIS node
%      (X 1223, |Y| 270 - the hoop widened 520 -> 540 so every rear pickup
%      sits at |Y| >= 265 beside the 460 mm engine)
%   D. rear lower wishbone FRONT leg at the main-hoop base (X 1223, |Y| 270, Z 83..110)
%   E. both rear-arm REAR legs on the main-hoop brace post at X 1660 (ASSUMED:
%      the brace foot X was not given; 1660 keeps the wishbone apex <= 75 deg
%      and the brace >= 30 deg from the hoop) |Y| 265..290
%   Rack: tie-rod inner X -290..-150, |Y| 100..135, Z 205..225 (behind the AIP,
%      ahead of the pedals / master cylinders, inside the 345 mm bulkhead)
%   Half-widths: front pickups 212..225 (cockpit rails 200 + 12..25 standoff),
%      rear 265..290. Wheelbase 1550, tracks 1250 / 1210 unchanged.
car = carMR001();
car.meta.name = 'MR002'; car.meta.hardpointSet = 'MR002 seed = MR001 geometry';
car.chassis.frontHoopX_mm = 416;
car.chassis.mainHoopX_mm  = 1223;
car.chassis.sideHalfWidth_mm = 200;
car.chassis.sideHalfWidthRear_mm = 253;            % + standoff 12..25 -> every rear pickup |Y| >= 265 (engine 460 wide, centred)
car.chassis.pickupStandoff_mm = [12 25];
car.chassis.frontHoopHalfWidth_mm = 212.5;     % 425 at the base
car.chassis.mainHoopHalfWidth_mm  = 270;       % 540 (was 520: rear pickups |Y| >= 265)
car.chassis.rearPostX_mm = 1660;               % main-hoop brace foot / rear pickup post (ASSUMED)
% MR002_POSTX (env var) overrides the post X for a rear-only re-solve (set 26 Oct 2026; unset = 1660)
xpEnv = str2double(getenv('MR002_POSTX')); if ~isnan(xpEnv), car.chassis.rearPostX_mm = xpEnv; end
car.chassis.sisBand_mm = [339 394];            % upper SIS centreline: top edge 290..345 above the lower rail's lowest point (F.6.4.4)
car.chassis.hoopBaseBand_mm = [83 200];        % lowest pickup above 82.7; run 1 (26 Oct) pinned at <= 110 cost caster (-4 deg), anti-dive (1 %) and Ackermann (-88 %): the node may sit anywhere on the hoop leg up to Z 200
car.chassis.halfShaftZ_mm = 255.8;             % diff output / wheel-centre height: the rear post legs straddle it by >= 48 mm (25 mm + radii)
car.design.apexAngleRange_deg = [55 78];       % rear legs 1223 -> 1660 need ~71 deg at the rear
yF = car.chassis.frontHoopHalfWidth_mm; yR = car.chassis.mainHoopHalfWidth_mm;
sis = car.chassis.sisBand_mm; base = car.chassis.hoopBaseBand_mm; xp = car.chassis.rearPostX_mm;
car.chassis.cornerBoxFront_mm = struct( ...
    'upper_mr', [416 yF sis(1); 416 yF sis(2)], ...
    'lower_mr', [416 yF base(1); 416 yF base(2)], ...
    'upper_mf', [-300 212 200; 350 225 420], ...
    'lower_mf', [-300 212 83; 350 225 300], ...
    'tie_inner', [-290 100 205; -150 135 225]);
car.chassis.cornerBoxRear_mm = struct( ...
    'upper_mf', [1223 yR sis(1); 1223 yR sis(2)], ...
    'lower_mf', [1223 yR base(1); 1223 yR base(2)], ...
    'upper_mr', [xp 265 car.chassis.halfShaftZ_mm + 60; xp 290 420], ...     % run 2: +48 gave 16 mm along the leg (the shaft rises in bump) -> +60 / -60
    'lower_mr', [xp 265 83; xp 290 car.chassis.halfShaftZ_mm - 60]);
car.steering.rackXRange_mm = [-290 -150];
car.steering.rackAheadOfFrontHoop = true;
gf = fullfile(fileparts(mfilename('fullpath')), '..', 'reports', 'MR002', 'MR002_geometry.mat');
if isfile(gf)
    D = load(gf);
    car.geometry.hpFront = D.hpFront; car.geometry.hpRear = D.hpRear;
    car.meta.hardpointSet = getfield_or(D, 'label', 'MR002 designed geometry');
    car.geometry.wheelbaseBallJoint_mm = D.hpRear.lower.ballJoint0(1) - D.hpFront.lower.ballJoint0(1);
end
end
