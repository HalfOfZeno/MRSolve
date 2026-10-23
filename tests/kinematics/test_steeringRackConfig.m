function tests = test_steeringRackConfig
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testVehicleParamsHasNarrcoRackFields(testCase)
vp = vehicleParams();
verifyTrue(testCase, isfield(vp, 'steeringRackModel'));
verifyTrue(testCase, isfield(vp, 'steeringRackTravelMm'));
verifyEqual(testCase, vp.steeringRackModel, 'Narrco 15T');
verifyGreaterThan(testCase, vp.steeringRackTravelMm, 0);
end

function testLateralGSweepUsesConfiguredRackTravel(testCase)
% core/runLateralGSweep.m must actually READ vp.steeringRackTravelMm (not
% ignore it / use a hardcoded literal) - verified by running with two very
% different configured values and confirming (a) the solver still
% converges and produces a sane, correctly-signed result in both cases,
% and (b) the two configurations do NOT produce numerically identical
% results (a hardcoded internal literal would still "work" but would be a
% no-op with respect to this field, which this catches).
hpFL = frontHardpoints(); hpRL = rearHardpoints();
vpNarrow = vehicleParams(); vpNarrow.steeringRackTravelMm = 10;
csweepNarrow = runLateralGSweep(hpFL, hpRL, vpNarrow, [-1.0, 0, 1.0]);
verifyTrue(testCase, all(csweepNarrow.convergedAll));
verifyEqual(testCase, csweepNarrow.rackFrontMm(2), 0, 'AbsTol', 1e-6);
verifyTrue(testCase, csweepNarrow.rackFrontMm(1) < 0 && csweepNarrow.rackFrontMm(3) > 0);

vpWide = vehicleParams(); vpWide.steeringRackTravelMm = 300;
csweepWide = runLateralGSweep(hpFL, hpRL, vpWide, [-1.0, 0, 1.0]);
verifyTrue(testCase, all(csweepWide.convergedAll));
verifyEqual(testCase, csweepWide.rackFrontMm(2), 0, 'AbsTol', 1e-6);
verifyTrue(testCase, csweepWide.rackFrontMm(1) < 0 && csweepWide.rackFrontMm(3) > 0);

verifyNotEqual(testCase, csweepNarrow.rackFrontMm(1), csweepWide.rackFrontMm(1));
end
