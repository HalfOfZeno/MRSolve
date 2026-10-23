function tests = test_singularity
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testOverArticulationDetected(testCase)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
% Far beyond any physically reasonable wheel travel - the linkage cannot
% reach this thetaL while keeping the kingpin length constant.
[~, flags] = solveCornerPose(hp, d, 500, 0);
verifyFalse(testCase, flags.converged);
end

function testModerateTravelConverges(testCase)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
[~, flags] = solveCornerPose(hp, d, 15, 0);
verifyTrue(testCase, flags.converged);
end

function testSingularityReportCountsFlags(testCase)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
thetaLvec = [0, 500, -500, 5];
flags = repmat(struct('converged', true, 'warnings', {{}}), 1, numel(thetaLvec));
for i = 1:numel(thetaLvec)
    [~, flags(i)] = solveCornerPose(hp, d, thetaLvec(i), 0);
end
report = singularityReport(flags, thetaLvec);
verifyEqual(testCase, report.numFlaggedSteps, 2);
end
