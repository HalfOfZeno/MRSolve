function tests = test_chassisPackaging
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testReturnsOneRowPerCheckedPoint(testCase)
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
summary = computeChassisPackaging(hpF, hpR, vp);
% 7 checked points per corner (both pivots of each wishbone, tie inner,
% bellcrank, damper) x 2 corners
verifyEqual(testCase, numel(summary.points), 14);
verifyTrue(testCase, all(cellfun(@(z) isempty(z) || any(strcmp(z, {'side structure', ...
    'inboard of side structure (cockpit)'})), {summary.points.zonePart})));
end

function testWorstClearanceMatchesMinAcrossPoints(testCase)
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
summary = computeChassisPackaging(hpF, hpR, vp);
verifyEqual(testCase, summary.worstClearanceMm, min([summary.points.clearanceMm]), 'AbsTol', 1e-9);
end

function testAnyInsideZoneMatchesPerPointFlags(testCase)
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
summary = computeChassisPackaging(hpF, hpR, vp);
verifyEqual(testCase, summary.anyInsideZone, any([summary.points.insideZone]));
end

function testPointInsideZoneIsFlaggedCorrectly(testCase)
% Construct a synthetic case: force the front tie-rod inner point INTO the
% zone by choosing a longitudinal/lateral window that brackets it, and by
% nudging its Z into the side structure's real-rule height range (lower
% member up to 345 mm above it) - confirms the sign convention (negative
% clearance = inside).
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
tmp = computeChassisPackaging(hpF, hpR, vp); band = tmp.bandZ;   % lower SI member .. +345 mm (F.6.4.4-6, F.7.5.3)
hpF.tie.inner0(3) = mean(band);
p = hpF.tie.inner0;
vp.chassisFrontHoopX = p(1) - 50;
vp.chassisMainHoopX  = p(1) + 50;
vp.chassisSideHalfWidth = abs(p(2)) + 50;
summary = computeChassisPackaging(hpF, hpR, vp);
row = summary.points(strcmp({summary.points.name}, 'front tie-rod inner'));
verifyTrue(testCase, row.insideZone);
verifyLessThan(testCase, row.clearanceMm, 0);
end

function testPointFarOutsideZoneHasPositiveClearance(testCase)
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
vp.chassisFrontHoopX = -5000; vp.chassisMainHoopX = -4900; vp.chassisSideHalfWidth = 1;
summary = computeChassisPackaging(hpF, hpR, vp);
verifyFalse(testCase, summary.anyInsideZone);
verifyGreaterThan(testCase, summary.worstClearanceMm, 0);
end

function testBandIsMeasuredFromLowerSISNotGround(testCase)
% The side structure spans from the lowest point of the Lower Side Impact
% member (vp.chassisLowerSISHeightMm above ground, V.1.4.2) up to 345 mm
% above it (F.6.4.4.b top edge limit; F.7.5.3 monocoque no-opening zone).
% R1-S4: it used to screen only the 290-345 mm band.
hpF = frontHardpoints(); hpR = rearHardpoints(); vp = vehicleParams();
vp.chassisLowerSISHeightMm = 80;
summary = computeChassisPackaging(hpF, hpR, vp);
verifyEqual(testCase, summary.bandZ, [80 425], 'AbsTol', 1e-12);
end
