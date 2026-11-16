function tests = test_buildTolerance
%TEST_BUILDTOLERANCE The build-tolerance table follows the standards (chassis/buildTolerance.m, rev 16 Nov 2026):
% ISO 13920 class B linear / angular, ISO 2768-1 m / c, and the stack-ups of the rows added with the engine pose, the
% production margins, the pedal box and the intake / exhaust.
tests = functiontests(localfunctions);
end

function testIso13920ClassB(tc)
T = buildTolerance();
verifyEqual(tc, T.lin([20 100 300 700 1500 3000 6000]), [1 2 2 3 4 6 8]);
verifyEqual(tc, [T.ang(300) T.ang(700) T.ang(1500)], [0.75 0.5 1/3], 'AbsTol', 1e-12);
end

function testIso2768(tc)
T = buildTolerance();
verifyEqual(tc, [T.m2768(20) T.m2768(100) T.m2768(300) T.m2768(700)], [0.2 0.3 0.5 0.8], 'AbsTol', 1e-12);
verifyEqual(tc, [T.c2768(20) T.c2768(100) T.c2768(300) T.c2768(700)], [0.5 0.8 1.2 2.0], 'AbsTol', 1e-12);
end

function testDerivedValues(tc)
T = buildTolerance();
verifyEqual(tc, T.tab, [16 23]);
verifyEqual(tc, [T.usis T.t11half T.pickup T.part], [2 1.5 2 2]);
verifyEqual(tc, T.cvAngle(420), atand(4 / 420), 'AbsTol', 1e-12);
verifyTrue(tc, all(cellfun(@(x) isnumeric(x) && isscalar(x) && x > 0, T.rows(:, 2))));
end

function testRowStacks(tc)
T = buildTolerance(); f = @(key) T.rows{find(cellfun(@(k) ~isempty(regexp(key, k, 'once')), T.rows(:, 1)), 1), 2};
verifyEqual(tc, f('FS T 7.3.1 | Engine above the T 7.3.1 skid line'), 2);
verifyEqual(tc, f('FS CV 1.3.1 | Intake envelope under the CV 1.3.1 surface'), 4 + 2 + 1.2, 'AbsTol', 1e-12);
verifyEqual(tc, f('FS CV 3.1.2 | Exhaust outlet behind the rear axle'), 4);
verifyEqual(tc, f('FS T 3.20.1 | Pedal box + master cylinders'), 2);
verifyEqual(tc, f('FS T 4.3.1 | Helmet to FH-top / MH-top line'), 4);
verifyEqual(tc, f('packaging | Exhaust envelope (STOPGAP) to the half shafts'), 4);
end
