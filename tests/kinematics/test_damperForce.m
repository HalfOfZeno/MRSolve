function tests = test_damperForce
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testZeroVelocityIsZeroForce(testCase)
vp = vehicleParams();
F = computeDamperForce(0, vp);
verifyEqual(testCase, F, 0, 'AbsTol', 1e-9);
end

function testSignMatchesCompressionVsRebound(testCase)
vp = vehicleParams();
Fcomp = computeDamperForce(50, vp);
Freb  = computeDamperForce(-50, vp);
verifyGreaterThan(testCase, Fcomp, 0);
verifyLessThan(testCase, Freb, 0);
end

function testForceMagnitudeIsMonotonicInVelocity(testCase)
% More damper velocity must never produce less force, on either side of
% the low/high-speed knee - a basic sanity check on the bilinear model's
% construction (both segments have a non-negative slope by design).
vp = vehicleParams();
v = [0 5 15 25 50 100 200 255];
F = computeDamperForce(v, vp);
verifyTrue(testCase, all(diff(F) >= -1e-9));
Fneg = computeDamperForce(-v, vp);
verifyTrue(testCase, all(diff(Fneg) <= 1e-9));
end

function testAnchorPointMatchesStiffestSettingCalibration(testCase)
% Regression test for the ONE real, chart-read data point this whole model
% is calibrated from: at the stiffest adjuster setting (LS=0 clicks from
% closed, HS=4.3 turns from open - i.e. scale=1, no softening), the model
% must reproduce the C12/R12 dyno sheet's own auto-scaled axis extremes
% (715N compression / 614N rebound, the digitised curve) at the sweep's top speed (255mm/s)
% 15 Nov 2026 (MRSolve Step 2, stale expectation): the 4 Nov MR005 spec audit re-digitised the C12/R12 sheet
% (_TTX25 MkII Dyno N vs mmps.pdf p.2): 780 / 684 N were the chart's AXIS limits; the LS0/HS4.3 curve itself reads
% 715 N compression / 614 N rebound at 254.8 mm/s (computeDamperForce.m FCompressionStiffAnchor / FReboundStiffAnchor).
% EXACTLY, since that is how the low/high-speed slopes were solved for.
vp = vehicleParams();
vp.damperLSClicksFromClosed = 0;
vp.damperHSTurnsFromOpen = 4.3;
Fcomp = computeDamperForce(255, vp);
Freb  = computeDamperForce(-255, vp);
verifyEqual(testCase, Fcomp, 715, 'AbsTol', 1e-6);
verifyEqual(testCase, Freb, -614, 'AbsTol', 1e-6);
end

function testCompressionStifferThanReboundAtSameSpeed(testCase)
% The datasheet's own anchor values are asymmetric (715N compression vs
% 614N rebound magnitude at the same speed/setting) - the model must
% preserve that asymmetry, not silently symmetrize it.
vp = vehicleParams();
Fcomp = computeDamperForce(100, vp);
Freb  = computeDamperForce(-100, vp);
verifyGreaterThan(testCase, Fcomp, abs(Freb));
end

function testSofterAdjusterSettingReducesForce(testCase)
% Opening the LS clicks and HS turns (softening both circuits) must
% reduce the force at a fixed velocity, and a fully-soft setting must
% never collapse to zero (a damper is never truly "off").
vp = vehicleParams();
vp.damperLSClicksFromClosed = 0;   % stiffest
vp.damperHSTurnsFromOpen = 4.3;
Fstiff = computeDamperForce(100, vp);

vp.damperLSClicksFromClosed = 25;  % softest
vp.damperHSTurnsFromOpen = 0;
Fsoft = computeDamperForce(100, vp);

verifyLessThan(testCase, Fsoft, Fstiff);
verifyGreaterThan(testCase, Fsoft, 0);
end

function testVectorizedInputMatchesElementwise(testCase)
vp = vehicleParams();
v = [-100 -25 0 10 200];
Fvec = computeDamperForce(v, vp);
Fscalar = arrayfun(@(vi) computeDamperForce(vi, vp), v);
verifyEqual(testCase, Fvec, Fscalar, 'AbsTol', 1e-9);
end

function testRealDetentSettingProducesNoWarning(testCase)
% Added 2026-09-27. The shipped default (10 clicks / 2 turns) and every
% other real physical detent (vp.damperLSClickOptions/damperHSTurnOptions)
% must NOT trigger the new not-a-real-detent warning.
vp = vehicleParams();
verifyWarningFree(testCase, @() computeDamperForce(100, vp));
for lsClicks = vp.damperLSClickOptions
    vp.damperLSClicksFromClosed = lsClicks;
    verifyWarningFree(testCase, @() computeDamperForce(100, vp));
end
vp2 = vehicleParams();
for hsTurns = vp2.damperHSTurnOptions
    vp2.damperHSTurnsFromOpen = hsTurns;
    verifyWarningFree(testCase, @() computeDamperForce(100, vp2));
end
end

function testNonDetentSettingWarns(testCase)
% Added 2026-09-27. A setting that isn't one of the TTX25 MkII's real
% physical detents (e.g. 12 clicks - the sheet was only ever swept at
% 0/2/4/6/10/15/25) must raise the new advisory warning, not fail silently.
vp = vehicleParams();
vp.damperLSClicksFromClosed = 12;
verifyWarning(testCase, @() computeDamperForce(100, vp), 'computeDamperForce:notARealLSDetent');

vp2 = vehicleParams();
vp2.damperHSTurnsFromOpen = 2.5;
verifyWarning(testCase, @() computeDamperForce(100, vp2), 'computeDamperForce:notARealHSDetent');
end
