function tests = test_engineOrientation
%TEST_ENGINEORIENTATION The CBR600RR placement is the one physical orientation that fits the car (user, 16 Nov 2026:
% "ensure you're orienting it the right way, test orientations").
%
% partGeometry(S, 'engine') maps the measured STEP cloud (chassis/data/CBR600RR_engine_frame.csv) into the car with the
% team CAD placement (EngineMounting.STEP: carX = engY + 730, carY = 715.16 - engX, carZ = engZ + 425, +Y RIGHT), then
% mirrors Y into MRSolve's Y-LEFT frame. MRSolve's frame (X rear, Y left, Z up) is LEFT-handed, so a real, unmirrored
% part must arrive through a map with det = -1. Of all 48 axis-aligned orientations (pinned at the countershaft spline
% end), only that map puts every mount boss on the frame's ENG_A..D (MR002F_variables.txt, CAD +Y right, mirrored) AND
% the spline on the LEFT (CBR600RR chain side) AND the head up and forward AND the sump down. The runner-up that is
% physically possible misses the bosses by ~60 mm RMS; the only closer one (29 mm) is the mirror image (det +1).
tests = functiontests(localfunctions);
end

function setupOnce(tc)
P = readmatrix(fullfile(suiteRoot(), 'chassis', 'data', 'CBR600RR_engine_frame.csv'));
G = partGeometry(struct('engineShift', 0, 'keepStockThrottles', true), 'engine');   % same points, same order
A = [P, ones(size(P, 1), 1)] \ G;                   % the affine map partGeometry applies (exact: 4 x 3)
tc.TestData.P = P; tc.TestData.M = round(A(1:3, :)', 6); tc.TestData.t = A(4, :);
yC = 1527 - 730; zC = 360 - 425;                    % countershaft line in the STEP frame (frame base: X 1527, Z 360)
d = hypot(P(:, 2) - yC, P(:, 3) - zC); ax = P(d < 10, :);
[~, k] = max(ax(:, 1)); tc.TestData.spline = [ax(k, 1), yC, zC];
tc.TestData.mounts = [1269.3 -185.7 374; 1276.6 176.3 380.5; 1595.5 75.8 513.1; 1595.5 -73.2 513.1]; % ENG_A..D, Y left
end

function testMapIsAPhysicalPlacement(tc)
M = tc.TestData.M;
tc.verifyEqual(abs(M), [0 1 0; 1 0 0; 0 0 1], 'AbsTol', 1e-9, 'engY -> car X, engX -> car Y, engZ -> car Z');
tc.verifyEqual(det(M), -1, 'AbsTol', 1e-9, 'MRSolve is left-handed: a real (unmirrored) part maps with det -1');
end

function testSplineOnTheLeftAtTheChainLine(tc)
s = tc.TestData.spline * tc.TestData.M' + tc.TestData.t;
tc.verifyEqual(s([1 3]), [1527 360], 'AbsTol', 1, 'countershaft axis at the frame-base sprocket X / Z');
tc.verifyGreaterThan(s(2), 115.8, 'spline end outboard of the sprocket plane, on the LEFT (+Y)');
tc.verifyLessThan(s(2), 115.8 + 40, 'spline end within a spline length of the sprocket plane');
end

function testHeadUpForwardSumpDown(tc)
P = tc.TestData.P; C = P * tc.TestData.M' + tc.TestData.t;
head = C(P(:, 3) > 150, :); sump = C(P(:, 3) < -300, :);
tc.verifyGreaterThan(mean(head(:, 3)), 550); tc.verifyLessThan(mean(sump(:, 3)), 150);
tc.verifyLessThan(mean(head(:, 1)), 1527 - 100, 'cylinders lean forward, toward the driver');
end

function testUniqueBestOfAll48Orientations(tc)
P = tc.TestData.P(1:2:end, :); spl = tc.TestData.spline; mnt = tc.TestData.mounts;
tgt = spl * tc.TestData.M' + tc.TestData.t; pr = perms(1:3); rms = []; dt = []; cur = NaN;
for ip = 1:6
    for sg = 0:7
        s = 1 - 2 * [bitget(sg, 1) bitget(sg, 2) bitget(sg, 3)]; M = zeros(3);
        for r = 1:3, M(r, pr(ip, r)) = s(r); end
        C = (P - spl) * M' + tgt; dm = zeros(4, 1);
        for m = 1:4, dm(m) = sqrt(min(sum((C - mnt(m, :)) .^ 2, 2))); end
        rms(end + 1) = sqrt(mean(dm .^ 2)); dt(end + 1) = det(M); %#ok<AGROW>
        if isequal(M, tc.TestData.M), cur = numel(rms); end
    end
end
[~, o] = sort(rms);
tc.verifyEqual(o(1), cur, 'the CAD placement is the best fit to the four mounts');
tc.verifyLessThan(rms(cur), 15, 'bosses within a bolt-hole radius / boss face of ENG_A..D');
tc.verifyGreaterThan(min(rms(dt == -1 & (1:numel(rms)) ~= cur)), 3 * rms(cur), 'next physical orientation is far off');
end
