function tests = test_core
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testRotationPreservesDistance(testCase)
p0 = [10 5 3]; axisPoint = [0 0 0]; axisDir = [1 0 0];
p1 = rotatePointAboutAxis(p0, axisPoint, axisDir, 37);
verifyEqual(testCase, norm(p1 - axisPoint), norm(p0 - axisPoint), 'AbsTol', 1e-9);
end

function testRotationAboutXKeepsX(testCase)
p0 = [10 5 3]; axisPoint = [2 0 0]; axisDir = [1 0 0];
p1 = rotatePointAboutAxis(p0, axisPoint, axisDir, 25);
verifyEqual(testCase, p1(1), p0(1), 'AbsTol', 1e-9);
end

function testRotationZeroIsIdentity(testCase)
p0 = [10 5 3]; axisPoint = [2 1 0]; axisDir = [0 1 1];
p1 = rotatePointAboutAxis(p0, axisPoint, axisDir, 0);
verifyEqual(testCase, p1, p0, 'AbsTol', 1e-9);
end

function testAlignVectors(testCase)
u = [1 0 0]; v = [0 1 0];
R = alignVectorsRotationMatrix(u, v);
verifyEqual(testCase, R * u', v', 'AbsTol', 1e-9);
verifyEqual(testCase, det(R), 1, 'AbsTol', 1e-9);
end

function testAlignVectorsIdentity(testCase)
u = [0.6 0.8 0]; v = u;
R = alignVectorsRotationMatrix(u, v);
verifyEqual(testCase, R, eye(3), 'AbsTol', 1e-9);
end

function testAlignVectorsOpposite(testCase)
u = [1 0 0]; v = [-1 0 0];
R = alignVectorsRotationMatrix(u, v);
verifyEqual(testCase, R * u', v', 'AbsTol', 1e-9);
end

function testLineIntersect(testCase)
[pt, par] = lineIntersect2D([0 0], [1 0], [1 -1], [0 1]);
verifyFalse(testCase, par);
verifyEqual(testCase, pt, [1 0], 'AbsTol', 1e-9);
end

function testLineIntersectParallel(testCase)
[~, par] = lineIntersect2D([0 0], [1 0], [0 1], [1 0]);
verifyTrue(testCase, par);
end
