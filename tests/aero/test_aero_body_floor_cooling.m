function tests = test_aero_body_floor_cooling
%TEST_AERO_BODY_FLOOR_COOLING Body drag build-up, radiator / duct cooling drag, ground-effect floor and the parts map
% builder (21 Nov 2026, body / cooling / undertray study; aero/aeroBodyDrag, aeroCooling*, aeroFloor*, aeroVlmGround,
% aeroMapParts).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
car = buildCar('MR002G');
% MR003 axle geometry (scored car RB_r6p3b): wheelbase 1.55, tracks 1.25 / 1.21, tyre 239 wide, 523 unloaded diameter
car.geometry.wheelbase_m = 1.55; car.geometry.trackFront_m = 1.25; car.geometry.trackRear_m = 1.21; car.geometry.tireSectionWidth_m = 0.239;
car.tires.unloadedDiameter_mm = 523; tc.TestData.car = car;
end

% ---------------------------------------------------------------- vortex lattice
function testVlmFreeAirFlatPlate(tc)
% AR 6 flat plate at 5 deg: Helmbold's low-AR lift slope 2 pi AR / (2 + sqrt(AR^2 + 4)) gives CL 0.395
x = linspace(0, 1, 11)'; z = 50 - x * tand(5);
R = aeroVlmGround(x, z, 6, 24, struct('ground', false));
verifyEqual(tc, R.ClA / 6, 2 * pi * deg2rad(5) * 6 / (2 + sqrt(40)), 'RelTol', 0.04);
end

function testVlmGroundEffectRaisesLift(tc)
% a wing near the ground carries more lift than in free air (image vortex), and the floor sign is downforce
x = linspace(0, 1, 21)'; z = 0.2 - x * tand(4);
Rf = aeroVlmGround(x, z + 50, 2, 12, struct('ground', false)); Rg = aeroVlmGround(x, z, 2, 12);
verifyGreaterThan(tc, Rg.ClA, Rf.ClA);
fl = aeroFloorDefaults(); [~, sh] = aeroFloorShape(fl);
verifyGreaterThan(tc, sh.ClAvlm, 0); verifyGreaterThan(tc, sh.kSpan, 0.6); verifyLessThan(tc, sh.kSpan, 0.95);
end

% ---------------------------------------------------------------- floor
function testFloorCalibrationSeniorZhang(tc)
% the 1-D channel with eta0 reproduces the measured diffuser-inlet suction of the Senior & Zhang 17 deg body
% (Cp -2.15 / -2.33 / -2.60 at 60 / 50 / 34 mm) within the measurement uncertainty band x 2
fl = aeroFloorDefaults(struct('x_le', 0, 'x_d', 0.777, 'th1_deg', 17, 'x_k', 0.777 + 0.538 / 2, 'th2_deg', 17, 'x_e', 0.777 + 0.538, ...
    'b_m', 0.157 + 1e-6, 'bc_m', 1e-6, 'WB_m', 1, 'inletKick_m', 0));
fl.zetaIn = 0.05; fl.zones = fl.zones(2); fl.zones.kSpan = 1; fl.zones.halfWidth_m = 0.157; fl.zones.halfWidthChannel_m = 0.157;
h = [60 50 34]; meas = [-2.15 -2.33 -2.60];
for k = 1:3
    [~, ~, ~, ~, inf_] = aeroFloor(fl, h(k), h(k));
    verifyEqual(tc, inf_.zones{1}(1).Cpt, meas(k), 'AbsTol', 0.15);
end
end

function testFloorPhysicsTrends(tc)
fl = aeroFloorDefaults(); fl = aeroFloorShape(fl);
[L0, D0, x0] = aeroFloor(fl, 35, 45);
verifyGreaterThan(tc, L0, 0.5); verifyLessThan(tc, L0, 3.0);                      % FS literature 0.5-2.1 m^2
verifyGreaterThan(tc, D0, 0); verifyGreaterThan(tc, L0 / D0, 5);                   % underbody L/D (FS CFD ~6)
verifyGreaterThan(tc, x0, 0); verifyLessThan(tc, x0, 2.0);
Lflat = aeroFloor(aeroFloorDefaults(struct('th1_deg', 0, 'th2_deg', 0, 'centreRise_m', 0)), 35, 45);
verifyLessThan(tc, Lflat, L0);                                                      % the diffuser makes the downforce
[Lw, ~, ~] = aeroFloor(aeroFloorDefaults(struct('b_m', 0.40)), 35, 45); verifyLessThan(tc, Lw, L0);   % narrower floor
L = aeroFloor(fl, [35 35], [45 45]); verifyEqual(tc, L, [L0 L0], 'AbsTol', 1e-12);  % vectorised
end

function testFloorRulesHelper(tc)
fl = aeroFloorDefaults(); c = aeroFloorRules(fl, tc.TestData.car, 35, 45);
verifyTrue(tc, c.pass, strjoin(c.fails, '; '));
bad = aeroFloorDefaults(struct('x_e', 2.10)); c2 = aeroFloorRules(bad, tc.TestData.car, 35, 45); verifyFalse(tc, c2.pass);
end

% ---------------------------------------------------------------- cooling
function testCoolingCoreSanity(tc)
cd = aeroCoolingDefaults(); r = aeroCoolingCore(5, cd.core);
verifyGreaterThan(tc, r.dP, 100); verifyLessThan(tc, r.dP, 300);                   % automotive cores 100-250 Pa at 5 m/s
verifyGreaterThan(tc, r.eps, 0); verifyLessThan(tc, r.eps, 1);
r2 = aeroCoolingCore(8, cd.core); verifyGreaterThan(tc, r2.Q, r.Q);                 % more air, more heat
verifyLessThan(tc, r.Q, r.mdot * 1007 * (cd.Tw_K - cd.Tamb_K));                    % below the air's capacity
end

function testCoolingDuctMomentumDrag(tc)
cd = aeroCoolingDefaults(); r = aeroCoolingDuct(20, cd);
verifyEqual(tc, r.D, r.mdot * (20 - r.Vex), 'RelTol', 1e-12);                      % D = mdot (V - V_exit)
verifyGreaterThan(tc, r.Vex, 0); verifyLessThan(tc, r.Vex, 20);
r30 = aeroCoolingDuct(30, cd); verifyEqual(tc, r30.CdA, r.CdA, 'RelTol', 0.2);      % close to a constant drag area
cdf = cd; cdf.fan.dp0_Pa = 250; rf = aeroCoolingDuct(10, cdf); r10 = aeroCoolingDuct(10, cd);
verifyGreaterThan(tc, rf.Q, r10.Q);                                                  % a fan in series helps at low speed
end

function testCoolingDesignAverages(tc)
cd = aeroCoolingDefaults(); t = (0:0.5:60)'; V = 15 + 5 * sin(t / 5);
d1 = aeroCoolingDesign(cd, 1, t, V); d2 = aeroCoolingDesign(cd, 2, t, V);
verifyEqual(tc, d2.Qavg_W, 2 * d1.Qavg_W, 'RelTol', 1e-12); verifyEqual(tc, d2.CdA_m2, 2 * d1.CdA_m2, 'RelTol', 1e-12);
verifyGreaterThan(tc, d1.mRad_kg, 0.8); verifyLessThan(tc, d1.mRad_kg, 4);
end

% ---------------------------------------------------------------- body
function testBodyDragBuildUp(tc)
car = tc.TestData.car; B = aeroBodyDrag(car);
verifyGreaterThan(tc, B.CdA, 0.45); verifyLessThan(tc, B.CdA, 0.9);                 % bare FS car (designAero 0.55)
verifyGreaterThan(tc, B.wheelShare, 0.30); verifyLessThan(tc, B.wheelShare, 0.55);  % wheels 35-50 % (Dominy)
bp = aeroBodyDefaults(car); bp.pods(2).A_front_m2 = 0; B2 = aeroBodyDrag(car, bp); verifyLessThan(tc, B2.CdA, B.CdA);
verifyEqual(tc, B.CdA, sum(B.rows.CdA_m2), 'RelTol', 1e-12);
end

% ---------------------------------------------------------------- map builder
function testMapPartsConstantsAndFloor(tc)
[m0, P] = fixtureParts();
m1 = aeroMapParts(m0, P, 'full', 90, 'T');
% constant parts: the floor constant and the body add exactly
P2 = P; P2.ut = [0 0 0.5 0]; P2.body = [0 0]; m2 = aeroMapParts(m0, P2, 'full', 90, 'T');
verifyEqual(tc, m1.ClA - m2.ClA, P.ut(1) * ones(size(m1.ClA)), 'AbsTol', 1e-12);
verifyEqual(tc, m1.CdA - m2.CdA, (P.ut(2) + P.body(1)) * ones(size(m1.CdA)), 'AbsTol', 1e-12);
% a struct body equal to the constant gives the identical map
P3 = P; P3.body = struct('CdA', P.body(1), 'z_m', P.body(2)); m3 = aeroMapParts(m0, P3, 'full', 90, 'T');
verifyEqual(tc, m3.ClA, m1.ClA); verifyEqual(tc, m3.CdA, m1.CdA); verifyEqual(tc, m3.CoP, m1.CoP); verifyEqual(tc, m3.zDrag_m, m1.zDrag_m);
% a modelled floor makes the map ride-height dependent
P4 = P; P4.ut = aeroFloorShape(aeroFloorDefaults()); m4 = aeroMapParts(m0, P4, 'full', 90, 'T');
verifyGreaterThan(tc, max(m4.ClA(:)) - min(m4.ClA(:)), 0.2);
mw = aeroMapParts(m0, P4, 'wings', 90, 'T'); mw0 = aeroMapParts(m0, P, 'wings', 90, 'T');
verifyEqual(tc, mw.ClA, mw0.ClA);                                                  % 'wings' never carries the floor
end

function [m0, P] = fixtureParts()
[HR, HF] = meshgrid([15 30 45 60 80], [0 15 35 50 60]);
m0 = struct('enabled', true, 'hF_mm', [0 15 35 50 60], 'hR_mm', [15 30 45 60 80], 'ClA', zeros(5), 'CdA', zeros(5), 'CoP', zeros(5), ...
    'ClA_F', zeros(5), 'ClA_R', zeros(5), 'zDrag_m', zeros(5), 'convention', 'cop', 'source', 'fixture'); %#ok<NASGU>
P.fw = struct('th', [-2.6 -1.3 0 1.3 2.6], 'ClA', [0.9649 0.97592 0.98236 1.0017 1.0157], 'CdAp', [0.067663 0.066912 0.067391 0.065782 0.066306], ...
    'CdAi', [0.1518 0.15263 0.15832 0.1626 0.16912], 'xcp', [0.24804 0.24589 0.24457 0.24101 0.23832], 'cx', 0.47316, 'dz', 0.16056, ...
    'xle', -0.81916, 'xlow', -0.73864, 'b', 1.420, 'hcs', [0.08 0.1 0.112 0.13 0.15 0.171 0.2 0.24 0.27 0.3 0.35 0.4 0.5 0.6 0.8 1 1.5 2], ...
    'Ev', [3.3473 2.8439 2.629 2.3818 2.1772 2.0143 1.846 1.6812 1.5901 1.5176 1.4251 1.3567 1.263 1.2029 1.1319 1.0928 1.0469 1.028]);
P.rw = struct('th', [-3 -1.5 0 1.5], 'ClA', [2.024 2.1237 2.2149 2.2813], 'CdA', [0.45273 0.48774 0.52241 0.5507], 'xcp', [0.30009 0.29146 0.28416 0.27839], 'le_x', 1.49090, 'zc', 0.90255);
P.ut = [1.90 0.16 0.45 0.07]; P.body = [0.50 0.35];
end
