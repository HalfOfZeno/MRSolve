function tests = test_compareChassisCandidates
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testComparesTwoCandidatesAndReturnsOneRowEach(testCase)
hpFBase = frontHardpoints(); hpRBase = rearHardpoints(); vpBase = vehicleParams();
[hpF1, hpR1, vp1, lbl1] = makeChassisCandidate(hpFBase, hpRBase, vpBase, struct('label', 'baseline'));
[hpF2, hpR2, vp2, lbl2] = makeChassisCandidate(hpFBase, hpRBase, vpBase, ...
    struct('label', 'WB+15', 'wheelbaseDeltaMm', 15));

candidates(1) = struct('hpF', hpF1, 'hpR', hpR1, 'vp', vp1, 'label', lbl1);
candidates(2) = struct('hpF', hpF2, 'hpR', hpR2, 'vp', vp2, 'label', lbl2);

results = compareChassisCandidates(candidates);
verifyEqual(testCase, numel(results), 2);
verifyEqual(testCase, results(1).label, 'baseline');
verifyEqual(testCase, results(2).label, 'WB+15');
verifyEqual(testCase, results(2).wheelbase, results(1).wheelbase + 15, 'AbsTol', 1e-9);
end

function testCandidateWithIllegalWheelbaseFailsRulesGate(testCase)
hpFBase = frontHardpoints(); hpRBase = rearHardpoints(); vpBase = vehicleParams();
[hpF1, hpR1, vp1, lbl1] = makeChassisCandidate(hpFBase, hpRBase, vpBase, ...
    struct('label', 'tooShort', 'wheelbaseDeltaMm', -100));  % well below V.1.2's 1525mm

candidates(1) = struct('hpF', hpF1, 'hpR', hpR1, 'vp', vp1, 'label', lbl1);
results = compareChassisCandidates(candidates);
verifyFalse(testCase, results(1).rulesPass);
verifyTrue(testCase, any(contains(results(1).rulesFailReasons, 'V.1.2')));
end
