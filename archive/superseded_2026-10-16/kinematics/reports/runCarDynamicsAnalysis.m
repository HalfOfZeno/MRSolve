function runCarDynamicsAnalysis()
%RUNCARDYNAMICSANALYSIS Whole-car (4-wheel) quasi-static cornering report,
%   layered on top of the per-corner and per-axle analyses in
%   runSuspensionSweep.m / runDesignAnalysis.m. Where those ask "what does
%   ONE corner (or one axle in roll) do", this script asks "what does the
%   WHOLE CAR look like, all four corners at once, across a lateral-g
%   sweep" - see core/runLateralGSweep.m for the full method and its
%   scope/limits (body roll plus the front steering-rack DOF solved for the
%   commanded steer; quasi-static, no tyre slip/compliance model).
%
%   For the interactive version of this same data, run
%   CarDynamicsExplorerApp instead.
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));

vp = vehicleParams();
hpFL = frontHardpoints();
hpRL = rearHardpoints();

%banner('FSAE SUSPENSION - WHOLE-CAR CORNERING (LATERAL-G SWEEP)');
fprintf(['This script sweeps lateral acceleration from -%.2fg to +%.2fg\n' ...
    '(vp.exampleLatAccelG) and, at each step: (1) finds the chassis roll angle\n' ...
    'from the single-DOF roll model already used in Section 1 of\n' ...
    'runDesignAnalysis.m, (2) converts that ONE shared roll angle into each\n' ...
    'axle''s own wheel travel via the paired roll-under-roll kinematics\n' ...
    '(core/runRollSweep.m), (3) solves for the rack displacement that achieves\n' ...
    'an illustrative target outer-wheel steer angle (added 2026-09-22 - a real\n' ...
    'steering-rack DOF, not just a reference number - see core/runLateralGSweep.m''s\n' ...
    'header for the full method and its ASSUMED-STEER-# tags), and (4) solves\n' ...
    'all FOUR corners through the real linkage, TURNED AND rolled, at that\n' ...
    'condition. The front wheels now actually turn in the 3-D view below.\n'], ...
    vp.exampleLatAccelG, vp.exampleLatAccelG);

ayGVec = linspace(-vp.exampleLatAccelG, vp.exampleLatAccelG, 7);
csweep = runLateralGSweep(hpFL, hpRL, vp, ayGVec);

fprintf('\n  %8s %10s %8s %10s %10s %14s %14s %14s %14s\n', 'a_y (g)', 'roll(deg)', '%LLTfr', 'rack(mm)', 'outer(deg)', 'FL load(N)', 'FR load(N)', 'RL load(N)', 'RR load(N)');
for i = 1:numel(ayGVec)
    lt = csweep.loadTransfer{i};
    if csweep.ayG(i) >= 0
        flOuterInner = [lt.outerFrontWheelN, lt.innerFrontWheelN];   % left outer when ayG>=0 per this project's sign convention
        rlOuterInner = [lt.outerRearWheelN,  lt.innerRearWheelN];
    else
        flOuterInner = [lt.innerFrontWheelN, lt.outerFrontWheelN];
        rlOuterInner = [lt.innerRearWheelN,  lt.outerRearWheelN];
    end
    fprintf('  %8.2f %10.2f %8.1f %10.1f %10.2f %14.0f %14.0f %14.0f %14.0f   %s\n', ...
        csweep.ayG(i), csweep.rollAngleDeg(i), csweep.pctLLTFront(i), ...
        csweep.rackFrontMm(i), csweep.steerOuterDeg(i), ...
        flOuterInner(1), flOuterInner(2), rlOuterInner(1), rlOuterInner(2), ...
        ternary(csweep.convergedAll(i), '', '[NOT CONVERGED]'));
end

fprintf(['\n  Reading this table: as |a_y| grows, load moves off the inner wheels\n' ...
    '  onto the outer wheels at both ends of the car. The %%LLTfr column (front\n' ...
    '  share of TOTAL lateral load transfer) is the single number most directly\n' ...
    '  tied to understeer/oversteer balance - see Section 1 of\n' ...
    '  runDesignAnalysis.m for the full explanation of that trend.\n']);

% Static render at the sweep's max positive lateral-g, all four corners.
iMax = numel(ayGVec);
hpFR = mirrorHardpoints(hpFL);
hpRR = mirrorHardpoints(hpRL);
corners = struct();
corners.FL = struct('hp', hpFL, 'pose', csweep.poseFL{iMax}, 'thetaBc', csweep.thetaBcFL(iMax));
corners.FR = struct('hp', hpFR, 'pose', csweep.poseFR{iMax}, 'thetaBc', csweep.thetaBcFR(iMax));
corners.RL = struct('hp', hpRL, 'pose', csweep.poseRL{iMax}, 'thetaBc', csweep.thetaBcRL(iMax));
corners.RR = struct('hp', hpRR, 'pose', csweep.poseRR{iMax}, 'thetaBc', csweep.thetaBcRR(iMax));

fig = figure('Color', [0.071 0.078 0.094], 'Position', [100 100 1100 800]);
ax = axes(fig);
ttl = sprintf('4-wheel assembly at a_y = %.2f g (roll = %.2f deg)', csweep.ayG(iMax), csweep.rollAngleDeg(iMax));
plotCarAssembly3D(corners, ax, ttl, true, vp);   % vp (NEW, Round 8) also
                                                   % draws the placeholder
                                                   % SIS keep-out zone - see
                                                   % viz/drawChassisEnvelope.m
figDir = fullfile(projectRoot, 'figures');
if ~exist(figDir, 'dir'), mkdir(figDir); end      % review R1-S10: folder may not exist
outPath = fullfile(figDir, 'CarAssembly_4Wheel_MaxLatG.png');
exportgraphics(fig, outPath, 'Resolution', 150, 'BackgroundColor', [0.071 0.078 0.094]);
close(fig);
fprintf('\n  4-wheel assembly figure saved: %s\n', outPath);
end

function v = ternary(cond, a, b)
if cond, v = a; else, v = b; end
end
