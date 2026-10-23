function guess = poseToGuess(pose)
%POSETOGUESS Continuation seed for solveCornerPose from an already-solved
%   pose (its upper-wishbone and upright-spin angles). Shared by the sweep
%   drivers (core/runSteerBumpGrid.m, core/runLateralGSweep.m).
guess = struct('thetaU', pose.thetaU, 'thetaSpin', pose.thetaSpin);
end
