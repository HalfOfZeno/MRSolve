function tests = test_structure
%TEST_STRUCTURE The suspension structure layer (14 Oct 2026): the upright
% and wishbone equilibria close, the load cases conserve the vehicle's
% forces, the tube sizing obeys its own criteria, and the whole driver runs
% on the default car.
tests = functiontests(localfunctions);
end

function testUprightAndWishboneEquilibrium(testCase)
car = carDerive(carDefault()); [hpF, ~] = carHardpoints(car); hp = hpF; d = deriveCornerGeometry(hp);
for th = [0 8]
    [pose, f] = solveCornerPose(hp, d, th, 5); verifyTrue(testCase, f.converged);
    tyre = [900, -2200, 1800];                                   % braking + outer-wheel lateral (inboard) + vertical
    F = cornerMemberForces(hp, d, pose, tyre);
    verifyTrue(testCase, F.ok);
    % upright: sum of forces (tyre + UBJ + LBJ + tie-rod outer) = 0
    tot = tyre + F.ballJoints.upper + F.ballJoints.lower + F.ballJoints.tieRodOuter;
    verifyEqual(testCase, tot, [0 0 0], 'AbsTol', 1e-6);
    % upright: moments about the LBJ = 0
    cp = F.contactPatch; M = cross(cp - pose.LBJ, tyre) + cross(pose.UBJ - pose.LBJ, F.ballJoints.upper) + cross(pose.TRO - pose.LBJ, F.ballJoints.tieRodOuter);
    verifyEqual(testCase, M, [0 0 0], 'AbsTol', 1e-3);
    % lower wishbone: chassis reactions + pushrod + ball-joint force = 0 (the pivots carry minus the chassis loads)
    legs = wishboneLegPoints(hp.lower); PO = getPushrodInboardPoint(hp, pose);
    thetaBc = solveBellcrank(hp, d, PO);
    RP = rotatePointAboutAxis(hp.bellcrank.pushrodArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
    eP = (RP - PO) / norm(RP - PO);
    armF = -F.ballJoints.lower + F.members.pushrod * eP - F.pivots.lowerFront - F.pivots.lowerRear;
    verifyEqual(testCase, armF, [0 0 0], 'AbsTol', 1e-6);
    Marm = cross(pose.LBJ - legs(1, :), -F.ballJoints.lower) + cross(PO - legs(1, :), F.members.pushrod * eP) + cross(legs(2, :) - legs(1, :), -F.pivots.lowerRear);
    verifyEqual(testCase, Marm, [0 0 0], 'AbsTol', 1e-3);
    % upper wishbone has no pushrod: its reactions balance the ball-joint force alone
    verifyEqual(testCase, -F.ballJoints.upper - F.pivots.upperFront - F.pivots.upperRear, [0 0 0], 'AbsTol', 1e-6);
    % rocker: the damper force balances the pushrod moment about the rocker axis
    RD = rotatePointAboutAxis(hp.bellcrank.damperArmPoint0, hp.bellcrank.pivot, hp.bellcrank.axisDir, thetaBc);
    eD = (hp.damper.chassisPoint - RD) / norm(hp.damper.chassisPoint - RD); uR = hp.bellcrank.axisDir / norm(hp.bellcrank.axisDir);
    Mr = dot(cross(RP - hp.bellcrank.pivot, -F.members.pushrod * eP) + cross(RD - hp.bellcrank.pivot, F.members.damper * eD), uR);
    verifyEqual(testCase, Mr, 0, 'AbsTol', 1e-3);
    verifyTrue(testCase, all(isfinite([F.members.upperFront F.members.upperRear F.members.lowerFront F.members.lowerRear F.members.tieRod F.members.pushrod F.members.damper])));
end
end

function testVerticalLoadCompressesThePushrodAndSpreadsToBothLegs(testCase)
car = carDerive(carDefault()); [hpF, ~] = carHardpoints(car); d = deriveCornerGeometry(hpF);
pose = solveCornerPose(hpF, d, 0, 0);
F = cornerMemberForces(hpF, d, pose, [0 0 1500]);
verifyLessThan(testCase, F.members.pushrod, 0);                   % the pushrod pushes the rocker: compression
verifyGreaterThan(testCase, abs(F.members.damper), 100);
% the leg forces scale linearly with the load
F2 = cornerMemberForces(hpF, d, pose, [0 0 3000]);
verifyEqual(testCase, F2.members.lowerFront, 2 * F.members.lowerFront, 'RelTol', 1e-9);
verifyEqual(testCase, F2.pivots.rockerPivot, 2 * F.pivots.rockerPivot, 'RelTol', 1e-9);
end

function testLoadCasesConserveTheVehicleForces(testCase)
car = carDefault();
LC = loadCases(car, struct('V', [15 20]));
verifyEqual(testCase, numel(LC), 6);
veh = build_vehicle(car); m = veh.mass_total;
c = LC(1);                                                        % max lateral
Fy = c.corners.FL(2) + c.corners.FR(2) + c.corners.RL(2) + c.corners.RR(2);
verifyEqual(testCase, Fy, m * c.ay, 'RelTol', 1e-9);
verifyGreaterThan(testCase, c.corners.FR(3), c.corners.FL(3));   % left turn: right wheels loaded
c = LC(2);                                                        % max braking: ground force rearward (+X)
Fx = c.corners.FL(1) + c.corners.FR(1) + c.corners.RL(1) + c.corners.RR(1);
verifyEqual(testCase, Fx, -m * c.ax, 'RelTol', 1e-9); verifyGreaterThan(testCase, Fx, 0);
c = LC(3); verifyTrue(testCase, c.FxAtWheelCentre); verifyEqual(testCase, c.corners.FL(1), 0);
c = LC(5); verifyEqual(testCase, c.corners.FL(3), 3 * c.staticFz(1), 'RelTol', 1e-9);
c = LC(6); verifyLessThan(testCase, c.corners.FL(2), 0);          % curb: lateral inboard on the left wheel
end

function testTubeSizingObeysItsCriteria(testCase)
st = structureDefaults();
m = struct('name', 'rod', 'length_mm', 400, 'tension_N', 3000, 'compression_N', 5000, 'tensionCase', 'a', 'compressionCase', 'b');
T = sizeTubes(m, st);
verifyTrue(testCase, T.ok(1)); verifyGreaterThanOrEqual(testCase, T.FoS_yield(1), st.safetyFactor); verifyGreaterThanOrEqual(testCase, T.FoS_buckling(1), st.safetyFactor);
% a longer tube needs a bigger one (buckling)
m2 = m; m2.length_mm = 900; T2 = sizeTubes(m2, st);
verifyGreaterThanOrEqual(testCase, T2.OD_mm(1), T.OD_mm(1));
% nothing in the catalogue holds 200 kN
m3 = m; m3.compression_N = 2e5; T3 = sizeTubes(m3, st); verifyFalse(testCase, T3.ok(1));
end

function testStructureRunsOnTheDefaultCar(testCase)
car = carDefault();
S = suspensionStructure(car, struct('V', [15 20]));
for c = {'front', 'rear'}
    R = S.(c{1});
    verifyGreaterThanOrEqual(testCase, numel(R.evaluations), 8);
    verifyGreaterThan(testCase, mean([R.evaluations.converged]), 0.8);
    verifyEqual(testCase, height(R.tubes), 6);                     % 4 legs + tie rod + pushrod
    verifyEqual(testCase, height(R.pickups), 7);
    verifyTrue(testCase, all(R.tubes.OD_mm > 0));
    verifyTrue(testCase, all(isfinite(R.perCase.lowerFront)));
end
verifyEqual(testCase, numel(S.summary), 2);
end
