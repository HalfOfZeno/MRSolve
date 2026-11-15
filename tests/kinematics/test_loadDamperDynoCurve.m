function tests = test_loadDamperDynoCurve
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testMissingPathReturnsNotOk(testCase)
[fcn, ok, msg] = loadDamperDynoCurve(fullfile(tempdir, 'does_not_exist_12345.csv'));
verifyFalse(testCase, ok);
verifyEmpty(testCase, fcn);
verifyNotEmpty(testCase, msg);
end

function testEmptyPathReturnsNotOk(testCase)
[fcn, ok, msg] = loadDamperDynoCurve('');
verifyFalse(testCase, ok);
verifyEmpty(testCase, fcn);
verifyNotEmpty(testCase, msg);
end

function testValidCsvParsesAndInterpolatesExactly(testCase)
csvPath = writeSyntheticDynoCsv(testCase);
[fcn, ok, msg] = loadDamperDynoCurve(csvPath);
verifyTrue(testCase, ok, msg);
verifyEqual(testCase, fcn(100), 400, 'AbsTol', 1e-6);
verifyEqual(testCase, fcn(-100), -350, 'AbsTol', 1e-6);
% Linear interpolation midpoint between (0,0) and (100,400) -> (50,200)
verifyEqual(testCase, fcn(50), 200, 'AbsTol', 1e-6);
end

function testMissingColumnDetected(testCase)
csvPath = fullfile(tempdir, sprintf('bad_dyno_%d.csv', round(rand()*1e9)));
fid = fopen(csvPath, 'w');
fprintf(fid, 'velocity_mmps,force_compression_N\n0,0\n100,400\n');
fclose(fid);
testCase.addTeardown(@() delete(csvPath));
[fcn, ok, msg] = loadDamperDynoCurve(csvPath);
verifyFalse(testCase, ok);
verifyEmpty(testCase, fcn);
verifyNotEmpty(testCase, msg);
end

function testNegativeVelocityRejected(testCase)
csvPath = fullfile(tempdir, sprintf('neg_dyno_%d.csv', round(rand()*1e9)));
fid = fopen(csvPath, 'w');
fprintf(fid, 'velocity_mmps,force_compression_N,force_rebound_N\n-10,0,0\n100,400,350\n');
fclose(fid);
testCase.addTeardown(@() delete(csvPath));
[~, ok, msg] = loadDamperDynoCurve(csvPath);
verifyFalse(testCase, ok);
verifyNotEmpty(testCase, msg);
end

function testComputeDamperForceFallsBackWhenPathUnset(testCase)
% Regression: default (empty) path must reproduce the exact pre-existing
% bilinear behaviour - same calibration-anchor check as
% tests/test_damperForce.m, repeated here to pin the fallback path.
vp = vehicleParams();
vp.damperDynoDataPath = '';
vp.damperLSClicksFromClosed = 0;
vp.damperHSTurnsFromOpen = 4.3;
F = computeDamperForce(255, vp);
% 15 Nov 2026 (Step 2, stale expectation): the bilinear fallback's anchor is the digitised 715 N (4 Nov spec audit),
% not the chart's 780 N axis limit (computeDamperForce.m)
verifyEqual(testCase, F, 715, 'AbsTol', 1e-6);
end

function testComputeDamperForceUsesRealDataWhenPathSet(testCase)
csvPath = writeSyntheticDynoCsv(testCase);
vp = vehicleParams();
vp.damperDynoDataPath = csvPath;
F = computeDamperForce(100, vp);
verifyEqual(testCase, F, 400, 'AbsTol', 1e-6);
Frebound = computeDamperForce(-100, vp);
verifyEqual(testCase, Frebound, -350, 'AbsTol', 1e-6);
end

function testComputeDamperForceFallsBackOnBadPath(testCase)
vp = vehicleParams();
vp.damperDynoDataPath = fullfile(tempdir, 'nonexistent_dyno_xyz.csv');
vp.damperLSClicksFromClosed = 0;
vp.damperHSTurnsFromOpen = 4.3;
warnState = warning('off', 'computeDamperForce:dynoLoadFailed');
testCase.addTeardown(@() warning(warnState));
F = computeDamperForce(255, vp);
% 15 Nov 2026 (Step 2, stale expectation): the bilinear fallback's anchor is the digitised 715 N (4 Nov spec audit),
% not the chart's 780 N axis limit (computeDamperForce.m)
verifyEqual(testCase, F, 715, 'AbsTol', 1e-6);
end

function csvPath = writeSyntheticDynoCsv(testCase)
% Synthetic (NOT real Ohlins data - no digitized real file exists yet)
% fixture purely to exercise the parser/interpolator's own logic.
csvPath = fullfile(tempdir, sprintf('synthetic_dyno_%d.csv', round(rand()*1e9)));
fid = fopen(csvPath, 'w');
fprintf(fid, 'velocity_mmps,force_compression_N,force_rebound_N\n');
fprintf(fid, '0,0,0\n');
fprintf(fid, '100,400,350\n');
fprintf(fid, '255,780,684\n');
fclose(fid);
testCase.addTeardown(@() delete(csvPath));
end
