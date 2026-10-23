function tests = test_camber_model
%TEST_CAMBER_MODEL The QSS camber the lap sim can see (8 Oct 2026): static +
% roll (as before) + aero heave + braking / traction pitch + compliance.
tests = functiontests(localfunctions);
end

function veh = fixture()
persistent V
if isempty(V), car = carDerive(carDefault()); V = build_vehicle(car); end
veh = V;
end

function testReducesToRollOnlyWithoutAeroPitchOrCompliance(testCase)
veh = fixture(); ay = [-12 -6 0 6 12];
[a1, b1, c1, d1] = camber_toward_turn(veh, ay);
[a2, b2, c2, d2] = camber_to_ground(veh, ay, 0, 0);
verifyEqual(testCase, [a2; b2; c2; d2], [a1; b1; c1; d1], 'AbsTol', 1e-12);
end

function testDownforceCompressesBothCornersAndFollowsTheTravelCurve(testCase)
veh = fixture(); k = veh.kin;
[cFL0, cFR0, cRL0, cRR0] = camber_to_ground(veh, 8, 0, 0);
[cFL, cFR, cRL, cRR, info] = camber_to_ground(veh, 8, 0, 1200);        % 1.2 kN of downforce
% travel = axle share / 2 / wheel rate
verifyEqual(testCase, info.travelF_mm, 1200 * veh.aero.CoP_front_frac / 2 / k.wheelRateF_Npmm, 'RelTol', 1e-9);
verifyEqual(testCase, info.travelR_mm, 1200 * (1 - veh.aero.CoP_front_frac) / 2 / k.wheelRateR_Npmm, 'RelTol', 1e-9);
% the SAE camber change is the travel curve's; v6 gains negative camber in bump
verifyLessThan(testCase, info.dCamberHeaveF, 0); verifyLessThan(testCase, info.dCamberHeaveR, 0);
% ...which helps the OUTER wheel (toward-turn up) and hurts the inner (down)
verifyEqual(testCase, cFR - cFR0, -info.dCamberHeaveF, 'AbsTol', 1e-9);   % ay > 0: right wheels outside
verifyEqual(testCase, cFL - cFL0, info.dCamberHeaveF, 'AbsTol', 1e-9);
verifyEqual(testCase, cRR - cRR0, -info.dCamberHeaveR, 'AbsTol', 1e-9);
verifyEqual(testCase, cRL - cRL0, info.dCamberHeaveR, 'AbsTol', 1e-9);
end

function testBrakingDivesTheFrontBySpringShareOnly(testCase)
veh = fixture(); k = veh.kin; m = veh.mass_total;
ax = -12;
[~, ~, ~, ~, info] = camber_to_ground(veh, 0, ax, 0);
dFz = m * abs(ax) * veh.cg_height / veh.wheelbase;                      % axle transfer to the front
verifyEqual(testCase, info.travelF_mm, dFz * (1 - k.antiDiveFront) / 2 / k.wheelRateF_Npmm, 'RelTol', 1e-9);
verifyEqual(testCase, info.travelR_mm, -dFz * (1 - k.antiLiftRear) / 2 / k.wheelRateR_Npmm, 'RelTol', 1e-9);
verifyGreaterThan(testCase, info.travelF_mm, 0); verifyLessThan(testCase, info.travelR_mm, 0);
% traction: the rear squats by (1 - anti-squat), the front lifts fully
[~, ~, ~, ~, infoT] = camber_to_ground(veh, 0, 8, 0);
dFzT = m * 8 * veh.cg_height / veh.wheelbase;
verifyEqual(testCase, infoT.travelR_mm, dFzT * (1 - k.antiSquatRear) / 2 / k.wheelRateR_Npmm, 'RelTol', 1e-9);
verifyEqual(testCase, infoT.travelF_mm, -dFzT / 2 / k.wheelRateF_Npmm, 'RelTol', 1e-9);
end

function testComplianceCamberSign(testCase)
% a real linkage gives the loaded (outside) wheel positive camber under the
% inboard force: camberPerFy < 0 -> outside wheel loses toward-turn camber
car = carDefault(); car.geometry.hpFront.compliance.camberPerFy = -3e-4;
veh = build_vehicle(carDerive(car));
[cFL0, cFR0] = camber_to_ground(fixture(), 10, 0, 0);
[cFL, cFR] = camber_to_ground(veh, 10, 0, 0);
Fy = veh.mass_total * 10 * veh.weight_dist_front / 2;
verifyEqual(testCase, cFR - cFR0, -(-3e-4 * -Fy), 'AbsTol', 1e-9);     % outer (right): toward = -(SAE); SAE change = c * (-Fy)
verifyLessThan(testCase, cFR, cFR0);
verifyEqual(testCase, cFL - cFL0, -3e-4 * Fy, 'AbsTol', 1e-9);          % inner: toward = +SAE
end

function testGgvStillBuildsAndAeroCamberCostsALittleGrip(testCase)
% the full QSS pipeline runs with the new camber model; with downforce the
% heave camber changes the lateral limit slightly (either way), never NaN
car = carDerive(carDefault()); veh = build_vehicle(car);
ggv = build_ggv(veh, [10 20 30]);
verifyTrue(testCase, all(isfinite(ggv.ay_max)));
veh0 = veh; veh0.kin = rmfield(veh0.kin, 'wheelRateF_Npmm');          % switches the new terms off
ggv0 = build_ggv(veh0, [10 20 30]);
verifyEqual(testCase, ggv.ay_max(1), ggv0.ay_max(1), 'RelTol', 0.02);    % 10 m/s: little downforce, little difference
verifyLessThan(testCase, abs(ggv.ay_max(3) / ggv0.ay_max(3) - 1), 0.08); % 30 m/s: a few percent at most
end
