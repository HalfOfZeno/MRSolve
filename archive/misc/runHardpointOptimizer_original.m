function runHardpointOptimizer()
%RUNHARDPOINTOPTIMIZER Top-level driver for main/optimizeHardpoints.m: runs
%   the automated hardpoint optimizer for BOTH front and rear corners,
%   SEPARATELY (the team's own scope choice, 2026-09-27 - see
%   optimizeHardpoints.m's header), each starting from the current shipped
%   baseline, then reports both results together (including a combined
%   rules-gate/packaging check using BOTH optimized corners at once - not
%   fed back into either optimization, since that would make them not
%   separate any more, but worth knowing about before trusting the pair).
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));

vp = vehicleParams();
hpF0 = frontHardpoints();
hpR0 = rearHardpoints();

fprintf('##########################################################\n');
fprintf('# Hardpoint optimizer - FRONT corner (rear held at baseline)\n');
fprintf('##########################################################\n');
[hpFOpt, ~, resultF] = optimizeHardpoints(hpF0, hpR0, vp, 'front');

fprintf('\n##########################################################\n');
fprintf('# Hardpoint optimizer - REAR corner (front held at baseline)\n');
fprintf('##########################################################\n');
[hpROpt, ~, resultR] = optimizeHardpoints(hpR0, hpF0, vp, 'rear');

fprintf('\n##########################################################\n');
fprintf('# Combined check: both optimized corners together (informational)\n');
fprintf('##########################################################\n');
fprintf(['Each corner above was optimized SEPARATELY against the OTHER axle''s\n' ...
    'BASELINE - this section checks the pair actually used TOGETHER, since\n' ...
    'that is the geometry that would really get built. Any new failure here\n' ...
    '(vs. each corner''s own individual constraint check above) is a real\n' ...
    'consequence of the "separately, not jointly" scope choice, worth a\n' ...
    'second pass if it shows up.\n']);
dF = deriveCornerGeometry(hpFOpt); dR = deriveCornerGeometry(hpROpt);
sweepF = runCornerSweep(hpFOpt, dF, linspace(-25,25,101), 0);
sweepR = runCornerSweep(hpROpt, dR, linspace(-25,25,101), 0);
shockF = computeShockStrokeUsage(sweepF.damperLength, vp.shockStrokeMax, sweepF.wheelTravel, vp);
gridF = runSteerBumpGrid(hpFOpt, dF, linspace(-25,25,11), linspace(-15,15,9));
pkgF = computePackagingClearance(hpFOpt, gridF, [-shockF.usableDroopMm, shockF.usableBumpMm]);
gate = checkRulesGate(vp, sweepF, sweepR, pkgF);
chassisPkg = computeChassisPackaging(hpFOpt, hpROpt, vp);
fprintf('  Combined rules gate: %s\n', tern(gate.allPass, 'PASS', 'FAIL'));
if ~gate.allPass
    for k = 1:numel(gate.failReasons)
        fprintf('    FAIL: %s\n', gate.failReasons{k});
    end
end
fprintf('  Combined SIS keep-out: %s\n', tern(chassisPkg.anyInsideZone, 'VIOLATION', 'clear'));

fprintf('\nDone. See main/optimizeHardpoints.m''s header for scope/objective sourcing,\n');
fprintf('and metrics/computeCornerDesignTargets.m for exactly what each target means\n');
fprintf('and why - read both before trusting hpFOpt/hpROpt over the shipped baseline.\n');

assignin('base', 'hpFOpt', hpFOpt);
assignin('base', 'hpROpt', hpROpt);
assignin('base', 'resultF', resultF);
assignin('base', 'resultR', resultR);
end

function s = tern(cond, a, b)
if cond, s = a; else, s = b; end
end
