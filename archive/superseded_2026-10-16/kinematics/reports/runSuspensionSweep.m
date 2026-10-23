function runSuspensionSweep()
%RUNSUSPENSIONSWEEP Top-level driver: builds the front and rear corner
%   models from the project hardpoints, sweeps wheel travel, computes all
%   kinematic outputs, checks for singularities/over-articulation, and
%   produces plots. Run directly (F5) or via the MATLAB MCP run_matlab_file
%   tool. The sweep itself lives in core/runCornerSweep.m so the
%   interactive viz/SuspensionExplorerApp.m can reuse the exact same logic.

thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));

vp = vehicleParams();

fprintf('=== FSAE Suspension Kinematics - Rigid Body Sweep ===\n\n');

%% Front corner (left)
hpFL = frontHardpoints();
dFL  = deriveCornerGeometry(hpFL);
sweepFL = runCornerSweep(hpFL, dFL, linspace(-25, 25, 101), 0);
fprintf('\n-- FRONT LEFT --\n');
singularityReport(sweepFL.flags, sweepFL.thetaL);

%% Rear corner (left)
hpRL = rearHardpoints();
dRL  = deriveCornerGeometry(hpRL);
sweepRL = runCornerSweep(hpRL, dRL, linspace(-25, 25, 101), 0);
fprintf('\n-- REAR LEFT --\n');
singularityReport(sweepRL.flags, sweepRL.thetaL);

%% Static (design ride height) summary
iZeroF = findClosest(sweepFL.thetaL, 0);
iZeroR = findClosest(sweepRL.thetaL, 0);
fprintf('\n=== Static (design ride height) summary ===\n');
printCornerSummary('Front-Left', sweepFL, iZeroF);
printCornerSummary('Rear-Left',  sweepRL, iZeroR);

%% Anti-geometry at ride height
antiDive  = computeAntiGeometry(hpFL, sweepFL.pose{iZeroF}, vp, 'antiDiveFront');
antiSquat = computeAntiGeometry(hpRL, sweepRL.pose{iZeroR}, vp, 'antiSquatRear');
antiLift  = computeAntiGeometry(hpRL, sweepRL.pose{iZeroR}, vp, 'antiLiftRear');
fprintf('Anti-dive (front, braking)  = %6.1f %%\n', antiDive);
fprintf('Anti-squat (rear, traction) = %6.1f %%\n', antiSquat);
fprintf('Anti-lift (rear, braking)   = %6.1f %%\n', antiLift);
fprintf('(See ASSUMPTIONS.md: these read as ~0 %% while wishbone axes are\n exactly parallel to vehicle-X, which is the case for the shipped hardpoints.)\n');

%% Plots
plotSweepMetrics(sweepFL, 'Front-Left');
plotSweepMetrics(sweepRL, 'Rear-Left');

figure('Name', 'Assembly views', 'Position', [100 100 1000 500]);
ax1 = subplot(1,2,1);
plotAssembly3D(hpFL, sweepFL.pose{iZeroF}, sweepFL.thetaBc(iZeroF), ax1);
ax2 = subplot(1,2,2);
plotAssembly3D(hpRL, sweepRL.pose{iZeroR}, sweepRL.thetaBc(iZeroR), ax2);

%% Ackermann (front axle)
hpFR = mirrorHardpoints(hpFL);
dFR  = deriveCornerGeometry(hpFR);
ack = computeAckermannSweep(hpFL, hpFR, dFL, dFR, vp, linspace(0, 30, 31));
figure('Name', 'Ackermann steering geometry');
% outer/inner by TURN DIRECTION (computeAckermannSweep.m's outerDeg/innerDeg,
% magnitudes) -- CORRECTED 2026-09-24 (review R1-S9): this plotted
% steerRight vs steerLeft, and +rack is a RIGHT turn, so "outer" was the
% inner wheel.
plot(ack.outerDeg, ack.innerDeg, 'b-', 'LineWidth', 1.5); hold on;
plot(ack.outerDeg, ack.idealInnerFromOuter, 'k--', 'LineWidth', 1.5);
grid on; xlabel('Outer wheel steer angle (deg)'); ylabel('Inner wheel steer angle (deg)');
legend('Actual', 'Ideal Ackermann (100%)', 'Location', 'best');
title('Ackermann steering geometry - front axle');

fprintf('\nDone. See ASSUMPTIONS.md for placeholder values that must be updated with real CAD data.\n');
end

function idx = findClosest(vec, val)
[~, idx] = min(abs(vec - val));
end

function printCornerSummary(label, sweep, idx)
fprintf('%-12s Camber=%7.2f deg   Toe=%7.3f deg   Caster=%6.2f deg   KPI=%6.2f deg\n', ...
    label, sweep.camberDeg(idx), sweep.toeDeg(idx), sweep.casterDeg(idx), sweep.kpiDeg(idx));
fprintf('%-12s RC height=%6.1f mm  Scrub=%6.1f mm   Trail=%6.1f mm   MotionRatio=%6.3f\n', ...
    '', sweep.rcHeight(idx), sweep.scrubRadius(idx), sweep.casterTrail(idx), sweep.motionRatio(idx));
end
