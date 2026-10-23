function tests = test_driveline
%TEST_DRIVELINE Chain geometry, the driveline spec and the sprocket
% optimizer on a short budget (14 Oct 2026).
tests = functiontests(localfunctions);
end

function testChainFormulae(testCase)
C = chainDrive(13, 52, 15.875, 400);
verifyEqual(testCase, C.ratio, 4);
verifyEqual(testCase, mod(C.links, 2), 0);
% the exact centre distance reproduces the link count through the forward formula
L = 2 * C.centre_mm / 15.875 + (13 + 52) / 2 + (52 - 13)^2 * 15.875 / (4 * pi^2 * C.centre_mm);
verifyEqual(testCase, L, C.links, 'AbsTol', 1e-6);
verifyTrue(testCase, abs(C.centre_mm - 400) < 15.875);                % within one pitch of the target
verifyGreaterThan(testCase, C.wrapFront_deg, 120);
end

function testSpecSheet(testCase)
car = carDefault();
S = drivelineSpec(car);
verifyEqual(testCase, height(S.gears), 6);
verifyTrue(testCase, issorted(S.gears.V_redline_kmh));                  % taller gears, higher speed
verifyEqual(testCase, S.finalDriveFromTeeth, S.finalDriveUsed, 'AbsTol', 1e-9);
verifyEqual(testCase, numel(S.lines), 3);
car.powertrain.driveline.final_drive = 3.5; S2 = drivelineSpec(car);
verifyEqual(testCase, numel(S2.lines), 4);                              % the mismatch note
end

function testOptimizerShortBudget(testCase)
car = carDefault();
[carOut, r] = optimizeDriveline(car, struct('nRatio', 3, 'front', 13, 'rear', 44:4:56, 'events', {{'Acceleration', 'Autocross'}}, 'V_grid', 0:1:45));
verifyEqual(testCase, height(r.ratioScan), 3);
verifyGreaterThanOrEqual(testCase, height(r.pairs), 1);
verifyTrue(testCase, isfield(r.best, 'chain'));
verifyEqual(testCase, carOut.powertrain.driveline.rearSprocketTeeth / carOut.powertrain.driveline.frontSprocketTeeth, carOut.powertrain.driveline.final_drive, 'AbsTol', 1e-9);
verifyLessThanOrEqual(testCase, r.J, r.J0 + 1e-9);                      % never worse than the start (else not applied)
verifyEqual(testCase, r.J0, 225, 'AbsTol', 1e-9);                       % 100 + 125 for the two events at their own times
end
