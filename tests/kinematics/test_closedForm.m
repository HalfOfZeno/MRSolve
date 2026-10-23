function tests = test_closedForm
%TEST_CLOSEDFORM The closed-form corner / bellcrank solver (8 Oct 2026)
% must reproduce the iterative solver it replaced wherever that one
% converged, close the loops to round-off, flag lock-out, and be much faster.
tests = functiontests(localfunctions);
end

function hps = corners()
hps = {frontHardpoints(), rearHardpoints(), placeholderFrontHardpoints(), placeholderRearHardpoints()};
end

function testPosesMatchTheIterativeSolver(testCase)
for c = corners()
    hp = c{1}; d = deriveCornerGeometry(hp);
    guess = [];
    for rack = [0 -20 20]
        if ~strcmpi(hp.corner, 'front') && rack ~= 0, continue, end
        for th = [0 -20:4:20]
            [pI, fI] = solveCornerPoseIterative(hp, d, th, rack, guess);
            [pC, fC] = solveCornerPose(hp, d, th, rack);
            if ~fI.converged, continue, end                                % the old solver gave up: nothing to compare
            guess = poseToGuess(pI);
            verifyTrue(testCase, fC.converged, sprintf('%s thetaL %g rack %g: closed form did not converge', hp.corner, th, rack));
            verifyEqual(testCase, pC.UBJ, pI.UBJ, 'AbsTol', 1e-5);
            verifyEqual(testCase, pC.TRO, pI.TRO, 'AbsTol', 1e-5);
            verifyEqual(testCase, pC.wheelCenter, pI.wheelCenter, 'AbsTol', 1e-5);
            verifyEqual(testCase, pC.spinAxis, pI.spinAxis, 'AbsTol', 1e-7);
            verifyEqual(testCase, pC.thetaU, pI.thetaU, 'AbsTol', 1e-5);
            verifyEqual(testCase, pC.thetaSpin, pI.thetaSpin, 'AbsTol', 1e-5);
            if isfield(hp, 'bellcrank')
                pin = getPushrodInboardPoint(hp, pC);
                [bI, LI, okI] = solveBellcrankIterative(hp, d, pin, []);
                [bC, LC, okC] = solveBellcrank(hp, d, pin);
                if okI
                    verifyTrue(testCase, okC); verifyEqual(testCase, bC, bI, 'AbsTol', 1e-5); verifyEqual(testCase, LC, LI, 'AbsTol', 1e-5);
                end
            end
        end
    end
end
end

function testLoopsCloseToRoundOff(testCase)
for c = corners()
    hp = c{1}; d = deriveCornerGeometry(hp);
    for th = -25:5:25
        [p, f] = solveCornerPose(hp, d, th, 0);
        if ~f.converged, continue, end
        verifyLessThan(testCase, abs(p.residuals.kingpin), 1e-9);
        verifyLessThan(testCase, abs(p.residuals.tieRod), 1e-9);
        verifyEqual(testCase, norm(p.UBJ - p.LBJ), d.kingpinLength0, 'AbsTol', 1e-9);
        verifyEqual(testCase, norm(p.TRO - p.TRI), d.tieRodLength0, 'AbsTol', 1e-9);
    end
    % the reference pose is exact: zero angles, the hardpoints themselves
    p0 = solveCornerPose(hp, d, 0, 0);
    verifyEqual(testCase, p0.thetaU, 0, 'AbsTol', 1e-9); verifyEqual(testCase, p0.thetaSpin, 0, 'AbsTol', 1e-9);
    verifyEqual(testCase, p0.wheelCenter, hp.wheel.center0, 'AbsTol', 1e-9);
end
end

function testSweepIsIdentical(testCase)
% the whole sweep (metrics included) through runCornerSweep, old vs new
hp = frontHardpoints(); d = deriveCornerGeometry(hp); th = linspace(-25, 25, 51);
new = runCornerSweep(hp, d, th, 0);
old = sweepWith(@solveCornerPoseIterative, @solveBellcrankIterative, hp, d, th);
ok = old.converged & new.converged;
verifyGreaterThan(testCase, nnz(ok), 40);
for f = {'camberDeg', 'toeDeg', 'rcHeight', 'scrubRadius', 'casterTrail', 'damperLength'}
    verifyEqual(testCase, new.(f{1})(ok), old.(f{1})(ok), 'AbsTol', 1e-5, f{1});
end
end

function testLockOutIsFlagged(testCase)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
d2 = d; d2.kingpinLength0 = d.kingpinLength0 + 400;             % no pose can close this
[p, f] = solveCornerPose(hp, d2, 5, 0);
verifyFalse(testCase, f.converged); verifyTrue(testCase, all(isfinite(p.UBJ)));   % nearest-to-closure pose, flagged
verifyTrue(testCase, any(contains(f.warnings, 'kingpin')));
d3 = d; d3.tieRodLength0 = d.tieRodLength0 + 300;
[~, f3] = solveCornerPose(hp, d3, 0, 0);
verifyFalse(testCase, f3.converged); verifyTrue(testCase, any(contains(f3.warnings, 'Tie rod')));
end

function testClosedFormIsFast(testCase)
hp = frontHardpoints(); d = deriveCornerGeometry(hp);
n = 300; th = linspace(-20, 20, n);
t = tic; for k = 1:n, solveCornerPose(hp, d, th(k), 0); end; tNew = toc(t) / n;
t = tic; g = []; for k = 1:n, [p, f] = solveCornerPoseIterative(hp, d, th(k), 0, g); if f.converged, g = poseToGuess(p); end, end; tOld = toc(t) / n;
verifyLessThan(testCase, tNew, tOld / 3);                        % typically 20-50x
verifyLessThan(testCase, tNew, 2e-3);                            % well under 2 ms a pose
end

function s = sweepWith(cornerFcn, bcFcn, hp, d, th)
% a minimal re-run of runCornerSweep's loop with the old solvers
n = numel(th); s.converged = true(1, n);
for f = {'camberDeg', 'toeDeg', 'rcHeight', 'scrubRadius', 'casterTrail', 'damperLength'}, s.(f{1}) = nan(1, n); end
[~, i0] = min(abs(th)); guess = []; bcGuess = []; rideG = []; rideBc = [];
for i = [i0:n, i0-1:-1:1]
    if i == i0 - 1, guess = rideG; bcGuess = rideBc; end
    [p, fl] = cornerFcn(hp, d, th(i), 0, guess);
    s.converged(i) = fl.converged;
    if ~fl.converged, continue, end
    guess = poseToGuess(p); if i == i0, rideG = guess; end
    [s.camberDeg(i), s.toeDeg(i)] = computeCamberToe(p.spinAxis, hp.side);
    [~, ~, kUp] = computeCasterKPI(p.kingpinDir, hp.side);
    cp = p.wheelCenter; cp(3) = p.wheelCenter(3) - hp.wheel.staticRadius;
    [s.scrubRadius(i), s.casterTrail(i)] = computeScrubCasterTrail(p.LBJ, kUp, cp, hp.side);
    s.rcHeight(i) = computeRollCenterFV(hp, p);
    [b, L, ok] = bcFcn(hp, d, getPushrodInboardPoint(hp, p), bcGuess);
    if ok, bcGuess = b; s.damperLength(i) = L; else, s.converged(i) = false; end
    if i == i0, rideBc = bcGuess; end
end
end
