function out = vizCarScene(ax, car, ayG, which)
%VIZCARSCENE Whole-car 3-D view at one lateral acceleration (body roll AND
% the front wheels steered by the rack DOF), any subset of corners.
%   out = vizCarScene(ax, car, 1.2)            all four corners
%   out = vizCarScene(ax, car, 1.2, 'front')   'all' | 'front' | 'rear'
if nargin < 4 || isempty(which), which = 'all'; end
[hpF, hpR] = carHardpoints(car);
vp = carToVp(car);
cs = runLateralGSweep(hpF, hpR, vp, ayG);
corners = struct();
if any(strcmp(which, {'all', 'front'}))
    corners.FL = struct('hp', hpF, 'pose', cs.poseFL{1}, 'thetaBc', cs.thetaBcFL(1));
    corners.FR = struct('hp', mirrorHardpoints(hpF), 'pose', cs.poseFR{1}, 'thetaBc', cs.thetaBcFR(1));
end
if any(strcmp(which, {'all', 'rear'}))
    corners.RL = struct('hp', hpR, 'pose', cs.poseRL{1}, 'thetaBc', cs.thetaBcRL(1));
    corners.RR = struct('hp', mirrorHardpoints(hpR), 'pose', cs.poseRR{1}, 'thetaBc', cs.thetaBcRR(1));
end
cla(ax);
ttl = sprintf('a_y = %+.2f g   roll %.2f deg   rack %.1f mm   outer steer %.1f deg', ayG, cs.rollAngleDeg(1), cs.rackFrontMm(1), cs.steerOuterDeg(1));
plotCarAssembly3D(corners, ax, ttl, true, vp);
out = cs;
end
