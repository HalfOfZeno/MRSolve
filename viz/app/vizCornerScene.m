function out = vizCornerScene(ax, hp, vp, thetaL, rackDisp, showLegend)
%VIZCORNERSCENE Solve one corner at (thetaL, rackDisp) and draw it into ax
% with the suite's 3-D renderer (viz/plotAssembly3D.m). Returns the solved
% pose, flags and bellcrank angle.
if nargin < 4 || isempty(thetaL), thetaL = 0; end
if nargin < 5 || isempty(rackDisp), rackDisp = 0; end
if nargin < 6 || isempty(showLegend), showLegend = true; end
d = deriveCornerGeometry(hp);
[pose, flags] = solveCornerPose(hp, d, thetaL, rackDisp);
thetaBc = NaN;
if flags.converged && isfield(hp, 'bellcrank')
    pin = getPushrodInboardPoint(hp, pose);
    thetaBc = solveBellcrank(hp, d, pin, []);
end
cla(ax);
plotAssembly3D(hp, pose, thetaBc, ax, showLegend, vp);
out = struct('pose', pose, 'flags', flags, 'thetaBc', thetaBc);
end
