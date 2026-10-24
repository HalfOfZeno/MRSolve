function tests = test_compliance
%TEST_COMPLIANCE Deformation effects (24 Oct 2026): the derived link /
% steering compliance (structure/linkCompliance.m, car/carCompliance.m), the
% frame roll split (carDerive rollFactor*) and the chassis stage of
% optimizeEverything (opt/private/stageChassis.m).
tests = functiontests(localfunctions);
end

function car = freshCar()
persistent C
if isempty(C)
    f = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24', 'setup_fresh.mat');
    D = carDefault();
    if isfile(f), S = load(f, 'car'); C = S.car; else, C = D; end
    % a car saved before the 24 Oct fields existed: take them from carDefault
    C.structure.compliance = D.structure.compliance;
    if ~isfield(C.steering, 'stiffness_NmPerDeg'), C.steering.stiffness_NmPerDeg = D.steering.stiffness_NmPerDeg; end
    if ~isfield(C.chassis, 'massPerStiffness_kgPerNmDeg'), C.chassis.massPerStiffness_kgPerNmDeg = D.chassis.massPerStiffness_kgPerNmDeg; end
    if ~isfield(C.chassis, 'torsionalStiffness_NmPerDeg'), C.chassis.torsionalStiffness_NmPerDeg = inf; end
    C.structure.compliance.model = 'derived';
    if isfield(C, 'derived'), C = rmfield(C, 'derived'); end
    C = carDerive(C, 'standard');
end
car = C;
end

function testManualDefaultIsByteIdentical(testCase)
car = carDerive(carDefault(), 'standard');
[cF, cR, src] = carCompliance(car);
verifyEqual(testCase, src, 'manual');
verifyEqual(testCase, [cF.toePerFy cF.camberPerFy cR.toePerFy cR.camberPerFy], zeros(1, 4));
verifyEqual(testCase, [car.derived.rollFactorFront car.derived.rollFactorRear], [1 1]);
veh = build_vehicle(car);
verifyEqual(testCase, [veh.kin.compCamberPerFyF veh.kin.compCamberPerFyR], [0 0]);
end

function testDerivedComplianceIsPhysical(testCase)
car = freshCar();
[cF, cR, src] = carCompliance(car);
verifyEqual(testCase, src, 'derived');
% the links are finite: every coefficient finite and non-zero
verifyTrue(testCase, all(isfinite([cF.toePerFy cF.camberPerFy cR.toePerFy cR.camberPerFy cF.toePerFx cR.camberPerFx])));
% an INBOARD lateral force on the loaded outer wheel gives it POSITIVE camber
% (the top leans outboard: camberPerFy > 0 per outboard force -> negative x
% (-Fy) ... the SAE camber of the loaded wheel goes positive); magnitude at
% 1.5 kN below 2 deg for a sane linkage
verifyGreaterThan(testCase, cF.camberPerFy, 0); verifyGreaterThan(testCase, cR.camberPerFy, 0);
verifyLessThan(testCase, 1500 * abs(cF.camberPerFy), 2); verifyLessThan(testCase, 1500 * abs(cR.camberPerFy), 2);
% the front steering compliance adds toe-OUT on the loaded (inboard-forced)
% outer wheel: toePerFy (per OUTBOARD force) carries the negative steering term
verifyGreaterThan(testCase, cF.toePerMz, 0);
verifyEqual(testCase, cF.toePerMz, 1 / car.steering.stiffness_NmPerDeg, 'RelTol', 1e-12);
verifyEqual(testCase, cR.toePerMz, 0);
% stiffer tabs -> less compliance (monotone)
c2 = car; c2.structure.compliance.pickupStiffness_Npmm = 4 * car.structure.compliance.pickupStiffness_Npmm;
c2 = carDerive(rmfield(c2, 'derived'), 'standard');
[~, cR2] = carCompliance(c2);
verifyLessThan(testCase, abs(cR2.camberPerFy), abs(cR.camberPerFy));
verifyNotEqual(testCase, c2.derived.key, car.derived.key);                 % the stiffness is in the cache key
% the two solvers read the same numbers
veh = build_vehicle(car);
verifyEqual(testCase, veh.kin.compCamberPerFyF, cF.camberPerFy, 'AbsTol', 1e-15);
M = transientBuildModel(car, veh);
verifyEqual(testCase, M.compToeFy(1), cF.toePerFy, 'AbsTol', 1e-15);
verifyEqual(testCase, M.compCamFy(3), cR.camberPerFy, 'AbsTol', 1e-15);
% rigid: zeros
c3 = car; c3.structure.compliance.model = 'rigid';
[cF3, ~, s3] = carCompliance(c3);
verifyEqual(testCase, s3, 'rigid'); verifyEqual(testCase, cF3.toePerFy, 0);
end

function testFrameTwistSplitsTheRoll(testCase)
car = freshCar();
c = car; c.chassis.torsionalStiffness_NmPerDeg = 1000;
c = carDerive(rmfield(c, 'derived'), 'standard');
d = c.derived;
verifyTrue(testCase, d.rollFactorFront ~= 1 && d.rollFactorRear ~= 1);
% the CG-weighted roll is unchanged: a_f * fF + (1 - a_f) * fR = 1
a = d.chassisCompliance.a_f;
verifyEqual(testCase, a * d.rollFactorFront + (1 - a) * d.rollFactorRear, 1, 'AbsTol', 1e-12);
% the end with the lower roll stiffness rolls more
if d.KphiFront_NmPerDeg < d.KphiRear_NmPerDeg, verifyGreaterThan(testCase, d.rollFactorFront, d.rollFactorRear);
else, verifyGreaterThan(testCase, d.rollFactorRear, d.rollFactorFront); end
veh = build_vehicle(c);
verifyEqual(testCase, veh.kin.rollFactorFront, d.rollFactorFront, 'AbsTol', 1e-15);
M = transientBuildModel(c, veh);
verifyEqual(testCase, M.rollFactorR, d.rollFactorRear, 'AbsTol', 1e-15);
% the camber-to-ground of the two axles moves apart with the twist
[cFL1, ~, cRL1] = camber_to_ground(build_vehicle(car), 1.2, 0, 0);
[cFL2, ~, cRL2] = camber_to_ground(veh, 1.2, 0, 0);
verifyTrue(testCase, abs(cFL1 - cFL2) > 1e-6 || abs(cRL1 - cRL2) > 1e-6);
end

function testChassisStagePicksAndPricesStiffness(testCase)
car = freshCar();
[c2, R] = optimizeEverything(car, struct('stages', {{'chassis'}}, 'quick', true, 'robust', struct('n', 0), 'chassisGrid', [800 1600 3000 inf]));
S = R.detail.chassis;
verifyEqual(testCase, R.compliance.source, 'derived');                         % the optimizer runs on the deforming car
verifyEqual(testCase, numel(S.points), 4);
verifyTrue(testCase, all(isfinite(S.points)));
verifyTrue(testCase, any(S.best == [800 1600 3000 inf]));
verifyEqual(testCase, c2.chassis.torsionalStiffness_NmPerDeg, S.best);
% the mass follows the stiffness: 3000 weighs more than 800 by 2200 x kg/(N m/deg)
verifyEqual(testCase, S.mass_kg(3) - S.mass_kg(1), 2200 * S.massPerStiffness, 'AbsTol', 1e-9);
verifyTrue(testCase, iscellstr(S.lines) && numel(S.lines) >= 5);
end
