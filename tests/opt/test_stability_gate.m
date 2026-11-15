function tests = test_stability_gate
%TEST_STABILITY_GATE The shared "did the transient re-check get worse" gate
% (opt/private/stabilityWorse.m via optimizeSetup / optimizeCar). A gate
% that lets an unstable car through is worse than no gate (2026-10-05).
tests = functiontests(localfunctions);
end

function s = S(K, SM, late, over)
s = struct('understeerGradient_degPerG', K, 'staticMargin20_NmPerDeg', SM, 'trailLateLimit_m', late, 'trailOvershoot_pct', over);
end

function [worse, r] = gate(s0, s1)
% stabilityWorse is private to opt/: reach it through optimizeSetup's folder
here = fileparts(which('optimizeSetup'));
old = cd(fullfile(here, 'private')); c = onCleanup(@() cd(old));
[worse, r] = stabilityWorse(s0, s1);
end

function testUnchangedIsNotWorse(testCase)
[w, r] = gate(S(1.0, 600, 3, 20), S(1.0, 600, 3, 20)); verifyFalse(testCase, w); verifyEmpty(testCase, r);
end

function testSmallDropInsideTheGoodZoneIsFine(testCase)
verifyFalse(testCase, gate(S(1.5, 600, 3, 20), S(0.8, 400, 2.5, 25)));    % still understeer, still stable, limit > 70 %
verifyFalse(testCase, gate(S(-2.0, -100, 2, 26), S(-1.8, -90, 2, 28)));   % bad car got slightly better
end

function testStableToUnstableIsRejected(testCase)
[w, r] = gate(S(1.0, 600, 3, 20), S(-0.99, 600, 3, 20)); verifyTrue(testCase, w); verifyTrue(testCase, contains(r{1}, 'understeer'));
[w, r] = gate(S(1.0, 600, 3, 20), S(1.0, -49, 3, 20));   verifyTrue(testCase, w); verifyTrue(testCase, contains(r{1}, 'static'));
verifyTrue(testCase, gate(S(-2.0, 100, 3, 20), S(-2.6, 100, 3, 20)));     % already oversteering and lost another 0.5
end

function testNaNAfterIsRejected(testCase)
verifyTrue(testCase, gate(S(1.0, 600, 3, 20), S(NaN, 600, 3, 20)));
verifyTrue(testCase, gate(S(1.0, 600, 3, 20), S(1.0, NaN, 3, 20)));
verifyTrue(testCase, gate(S(1.0, 600, 3, 20), S(1.0, 600, NaN, 20)));     % late limit lost
verifyFalse(testCase, gate(S(1.0, 600, NaN, 20), S(1.0, 600, NaN, 20)));  % never had one: not a regression
end

function testTrailBrakingTerms(testCase)
% 15 Nov 2026 (Step 2, stale expectation): the 25 Oct fix allows one 0.25 m bisection step below 70 % (maneuverTrailBrake
% reports the late limit to 0.25 m), so from 3.0 m the gate trips below 0.7 x 3 - 0.25 = 1.85 m (was 2.1 m)
verifyTrue(testCase, gate(S(1, 600, 3, 25), S(1, 600, 1.8, 25)));          % late limit < 70 % - one step
verifyFalse(testCase, gate(S(1, 600, 3, 25), S(1, 600, 1.9, 25)));
verifyFalse(testCase, gate(S(1, 600, 3, 25), S(1, 600, 2.0, 25)));          % 2.0 m: inside the step allowance
verifyTrue(testCase, gate(S(1, 600, NaN, 25), S(1, 600, NaN, 40)));        % overshoot +15 past 30 %
verifyFalse(testCase, gate(S(1, 600, NaN, 25), S(1, 600, NaN, 29)));
verifyFalse(testCase, gate(S(1, 600, NaN, 35), S(1, 600, NaN, 42)));       % +7 only
end
