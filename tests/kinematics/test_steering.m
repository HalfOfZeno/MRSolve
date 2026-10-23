function tests = test_steering
%TEST_STEERING The steering system module (14 Oct 2026): rack geometry
% from the hardpoints, ratios consistent with the derived steer sweep, the
% hairpin handwheel angle, a finite effort chain that scales with the
% steering arm, the column, and the rule rows.
tests = functiontests(localfunctions);
end

function testRackRatiosAndHairpin(testCase)
car = carDerive(carDefault());
S = steeringSystem(car);
[hpF, ~] = carHardpoints(car);
verifyEqual(testCase, S.rack.lengthInnerPivots_mm, 2 * abs(hpF.tie.inner0(2)), 'AbsTol', 1e-9);
verifyEqual(testCase, S.rack.turnsLockToLock, car.steering.rackTravel_mm / 87.88, 'RelTol', 1e-9);
verifyEqual(testCase, S.ratio.roadWheelPerRackMm_degPerMm, car.derived.steerPerRackMm_degPerMm);
verifyEqual(testCase, S.ratio.overall, (360 / 87.88) / abs(car.derived.steerPerRackMm_degPerMm), 'RelTol', 1e-9);
verifyEqual(testCase, S.ratio.hairpinNeed_deg, hairpinSteerNeed(1535, 1220, carToVp(car).overallWidthMm), 'AbsTol', 1e-6);
% v6 with the 80 mm placeholder rack cannot reach the hairpin steer (8.6 deg outer at full lock)
verifyFalse(testCase, S.ratio.hairpinOk); verifyTrue(testCase, isnan(S.ratio.rackForHairpin_mm));
verifyEqual(testCase, height(S.rules), 5);
verifyFalse(testCase, S.rules.Pass(end));
end

function testHairpinReachableWithALongerRack(testCase)
% v6 steers ~0.22 deg of road wheel per mm of rack (outer 17.5 deg at +-80 mm),
% so the 21.4 deg hairpin needs ~98 mm of rack each way: 220 mm lock to lock
% reaches it, 160 does not (the optimized corners of Oct 2026 get there at
% 130-150 mm because their steering arm is shorter)
car = carDefault(); car.steering.rackTravel_mm = 220; car = carDerive(car);
S = steeringSystem(car, struct('ayG', 1.2));
verifyTrue(testCase, S.ratio.hairpinOk);
verifyGreaterThan(testCase, S.ratio.rackForHairpin_mm, 80); verifyLessThanOrEqual(testCase, S.ratio.rackForHairpin_mm, 110 + 1e-6);
verifyEqual(testCase, S.ratio.handwheelForHairpin_deg, S.ratio.rackForHairpin_mm / 87.88 * 360, 'RelTol', 1e-9);
verifyTrue(testCase, S.rules.Pass(end));
end

function testEffortChain(testCase)
car = carDerive(carDefault());
S = steeringSystem(car, struct('ayG', 1.2));
E = S.effort;
verifyTrue(testCase, all(isfinite([E.kingpinTorque_Nm, E.tieRodForce_N, E.rackForce_N, E.handwheelTorque_Nm, E.rimForce_N])));
verifyGreaterThan(testCase, E.Fz_N(1), E.Fz_N(2));                         % outer wheel carries more
verifyGreaterThan(testCase, E.kingpinTorque_Nm(1), E.kingpinTorque_Nm(2));
verifyEqual(testCase, E.handwheelTorque_Nm, E.rackForce_N * 0.08788 / (2 * pi) / car.steering.efficiency, 'RelTol', 1e-9);
verifyEqual(testCase, E.rimForce_N, E.handwheelTorque_Nm / 0.127, 'RelTol', 1e-9);
% a harder corner needs more effort
S2 = steeringSystem(car, struct('ayG', 1.5));
verifyGreaterThan(testCase, S2.effort.handwheelTorque_Nm, E.handwheelTorque_Nm);
end

function testColumnAndRuleRows(testCase)
car = carDerive(carDefault());
S = steeringSystem(car, struct('ayG', 1.0));
verifyEqual(testCase, S.column.pinion_mm, S.rack.centre_mm);
verifyEqual(testCase, S.column.length_mm, norm(car.steering.wheelCentre_mm - S.rack.centre_mm), 'RelTol', 1e-9);
verifyTrue(testCase, S.column.uJoints >= 1);                                 % a 50-ish deg column needs at least one
verifyTrue(testCase, any(strcmp(S.rules.Rule, 'V.3.2.5')) && any(strcmp(S.rules.Rule, 'F.5.7.5')));
verifyTrue(testCase, S.rules.Pass(strcmp(S.rules.Rule, 'F.5.7.5')));                % the default handwheel sits 230 mm behind the placeholder hoop
verifyEqual(testCase, numel(S.lines), 4);
car.steering.wheelCentre_mm(1) = 350;                                        % 300 mm behind the hoop: F.5.7.5 fails
S3 = steeringSystem(car, struct('ayG', 1.0));
verifyFalse(testCase, S3.rules.Pass(strcmp(S3.rules.Rule, 'F.5.7.5')));
end
