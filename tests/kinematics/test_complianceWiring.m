function tests = test_complianceWiring
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testEstimateCornerLateralForceScalesWithAssumedMu(testCase)
vp = vehicleParams();
vp.tireMuyAssumed = 1.5;
Fy = estimateCornerLateralForce(1000, vp);
verifyEqual(testCase, Fy, 1500, 'AbsTol', 1e-9);
end

function testEstimateCornerLateralForceDefaultsToVehicleParams(testCase)
Fy = estimateCornerLateralForce(1000);
vp = vehicleParams();
verifyEqual(testCase, Fy, vp.tireMuyAssumed * 1000, 'AbsTol', 1e-9);
end

function testShippedHardpointComplianceIsAnExactNoOp(testCase)
% Regression/safety: with the shipped hp.compliance.* still all zero
% (PLACEHOLDER), running the estimated force through complianceStub must
% return EXACTLY zero deltas - this is the property Section 1b of
% main/runDesignAnalysis.m relies on to claim "nothing else changes."
hpF = frontHardpoints();
vp = vehicleParams();
Fy = estimateCornerLateralForce(1200, vp);
delta = complianceStub(struct('Fy', Fy, 'Mz', 0), hpF.compliance);
verifyEqual(testCase, delta.toeDeg, 0);
verifyEqual(testCase, delta.camberDeg, 0);
end

function testNonzeroCoefficientsProduceCorrectlySignedNonzeroDelta(testCase)
% With synthetic (test-only) nonzero coefficients, the wiring must
% actually respond - proving the machinery works, not just that it is
% inert at the shipped hardpoints' zero coefficients.
vp = vehicleParams();
Fy = estimateCornerLateralForce(1200, vp);  % positive: outer wheel gains load
coeffs = struct('toePerFy', 0.0002, 'camberPerFy', -0.0001, 'toePerMz', 0);
delta = complianceStub(struct('Fy', Fy, 'Mz', 0), coeffs);
verifyEqual(testCase, delta.toeDeg, 0.0002*Fy, 'AbsTol', 1e-9);
verifyEqual(testCase, delta.camberDeg, -0.0001*Fy, 'AbsTol', 1e-9);
verifyGreaterThan(testCase, delta.toeDeg, 0);
verifyLessThan(testCase, delta.camberDeg, 0);
end
