function tests = test_ltsExport
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testExportMatchesRunDesignAnalysisFormulas(testCase)
% Cross-check: the exported motion ratio / LLTD_front must exactly match
% what main/runDesignAnalysis.m's own Section 1 pipeline computes for the
% same hardpoints (same underlying shared metrics functions) - this
% catches any drift between the two call sites.
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
pkg = exportVehicleDynamicsForLTS(hpF, hpR, vp);

dF = deriveCornerGeometry(hpF); dR = deriveCornerGeometry(hpR);
sweepF = runCornerSweep(hpF, dF, linspace(-25,25,101), 0);
sweepR = runCornerSweep(hpR, dR, linspace(-25,25,101), 0);
iF = findClosestIndex(sweepF.thetaL, 0);
iR = findClosestIndex(sweepR.thetaL, 0);
verifyEqual(testCase, pkg.motionRatioFront, sweepF.motionRatio(iF), 'AbsTol', 1e-9);
verifyEqual(testCase, pkg.motionRatioRear, sweepR.motionRatio(iR), 'AbsTol', 1e-9);

wheelRateF = computeWheelRate(vp.springRateFront, sweepF.motionRatio(iF)^2);
wheelRateR = computeWheelRate(vp.springRateRear, sweepR.motionRatio(iR)^2);
[~, ~, pctFront] = computeRollStiffness(vp, wheelRateF, wheelRateR);
verifyEqual(testCase, pkg.LLTD_front, pctFront/100, 'AbsTol', 1e-9);
end

function testDefaultArgumentsWork(testCase)
pkg = exportVehicleDynamicsForLTS();
verifyTrue(testCase, isfinite(pkg.LLTD_front));
verifyGreaterThan(testCase, pkg.LLTD_front, 0);
verifyLessThan(testCase, pkg.LLTD_front, 1);
end

function testCsvExportWritesTwoWellFormedFiles(testCase)
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
outPath = fullfile(tempdir, sprintf('lts_export_test_%d', round(rand()*1e9)));
pkg = exportVehicleDynamicsForLTS(hpF, hpR, vp, outPath);
verifyTrue(testCase, isfile(pkg.summaryCsvPath));
verifyTrue(testCase, isfile(pkg.curvesCsvPath));
summaryT = readtable(pkg.summaryCsvPath);
verifyEqual(testCase, height(summaryT), 1);
verifyTrue(testCase, ismember('LLTD_front', summaryT.Properties.VariableNames));
curvesT = readtable(pkg.curvesCsvPath);
verifyEqual(testCase, height(curvesT), 101);
delete(pkg.summaryCsvPath);
delete(pkg.curvesCsvPath);
end

function testCurveLengthsMatchSweepResolution(testCase)
pkg = exportVehicleDynamicsForLTS();
verifyEqual(testCase, numel(pkg.wheelTravelMmFront), 101);
verifyEqual(testCase, numel(pkg.camberDegFront), 101);
verifyEqual(testCase, numel(pkg.toeDegFront), 101);
verifyEqual(testCase, numel(pkg.wheelTravelMmRear), 101);
verifyEqual(testCase, numel(pkg.camberDegRear), 101);
verifyEqual(testCase, numel(pkg.toeDegRear), 101);
end

function testExportUnitsMatchLTSInputs(testCase)
% R1-S5: the LTS roll_stiffness_from_springs takes lb/in, N*m/rad and a
% spring/wheel MOTION-RATIO MAGNITUDE -- feeding it the exported fields
% must reproduce this project's own roll-stiffness split
pkg = exportVehicleDynamicsForLTS();
vp = vehicleParams();
verifyEqual(testCase, pkg.springRateFront_lbin, vp.springRateFront / 0.1751268, 'RelTol', 1e-12);
verifyEqual(testCase, pkg.arbStiffnessFront_Nm_per_rad, vp.arbStiffnessFront * 180/pi, 'RelTol', 1e-12);
kF = pkg.springRateFront_lbin * 175.1268 * pkg.motionRatioFrontAbs^2;   % LTS: N/m at the wheel
kR = pkg.springRateRear_lbin  * 175.1268 * pkg.motionRatioRearAbs^2;
KF = 0.5 * pkg.track_front_m^2 * kF + pkg.arbStiffnessFront_Nm_per_rad;
KR = 0.5 * pkg.track_rear_m^2  * kR + pkg.arbStiffnessRear_Nm_per_rad;
verifyEqual(testCase, KF / (KF + KR), pkg.LLTD_front, 'AbsTol', 1e-6);
end

function testExportFlagsInvalidMotionRatioAndRollCamber(testCase)
% R3-S6 / R3-S2: the placeholder bellcrank extends the damper in bump, so
% the export must say its stiffness numbers are not valid; the roll-camber
% coefficients come from the hardpoints
pkg = exportVehicleDynamicsForLTS(placeholderFrontHardpoints(), placeholderRearHardpoints(), vehicleParams());   % old placeholder corners (test fixture)
verifyFalse(testCase, pkg.motionRatioValid);
verifyGreaterThan(testCase, pkg.roll_camber_coeff_front, 0);
verifyLessThan(testCase, pkg.roll_camber_coeff_front, 1);
verifyGreaterThan(testCase, pkg.roll_gradient_deg_per_g, 0);
end
