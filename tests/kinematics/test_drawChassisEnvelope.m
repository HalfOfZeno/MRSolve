function tests = test_drawChassisEnvelope
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
thisFile = mfilename('fullpath');
projectRoot = fileparts(fileparts(thisFile));
addpath(genpath(projectRoot));
end

function testDrawsWithoutErrorIntoExistingAxes(testCase)
vp = vehicleParams();
pal = vizPalette();
fig = figure('Visible', 'off');
ax = axes(fig);
hold(ax, 'on');
drawChassisEnvelope(ax, vp, pal);
verifyTrue(testCase, isgraphics(ax));
% Drawn geometry uses HandleVisibility='off' (this project's convention,
% see viz/drawGroundPlane.m etc.) so get(ax,'Children') would miss it -
% allchild() sees hidden-handle objects too. Should have added at least
% the patch (fill) plus 12 dashed edge lines plus the label text.
kids = allchild(ax);
verifyGreaterThanOrEqual(testCase, numel(kids), 13);
close(fig);
end

function testPlotAssembly3DAcceptsOptionalVpWithoutError(testCase)
% Every existing call site omits vp - confirm that still works (backward
% compatibility), AND that passing it draws the extra envelope geometry
% without error.
hp = frontHardpoints();
d = deriveCornerGeometry(hp);
[pose, flags] = solveCornerPose(hp, d, 5, 0);
verifyTrue(testCase, flags.converged);

fig1 = figure('Visible', 'off'); ax1 = axes(fig1);
plotAssembly3D(hp, pose, [], ax1, true);   % vp omitted - must still work
verifyTrue(testCase, isgraphics(ax1));
close(fig1);

vp = vehicleParams();
fig2 = figure('Visible', 'off'); ax2 = axes(fig2);
plotAssembly3D(hp, pose, [], ax2, true, vp);   % vp passed - envelope drawn
verifyTrue(testCase, isgraphics(ax2));
close(fig2);
end

function testPlotCarAssembly3DAcceptsOptionalVpWithoutError(testCase)
hpFL = frontHardpoints();
dFL = deriveCornerGeometry(hpFL);
[poseFL, flagsFL] = solveCornerPose(hpFL, dFL, 5, 0);
verifyTrue(testCase, flagsFL.converged);
corners = struct();
corners.FL = struct('hp', hpFL, 'pose', poseFL, 'thetaBc', []);

fig1 = figure('Visible', 'off'); ax1 = axes(fig1);
plotCarAssembly3D(corners, ax1);   % vp omitted - must still work
verifyTrue(testCase, isgraphics(ax1));
close(fig1);

vp = vehicleParams();
fig2 = figure('Visible', 'off'); ax2 = axes(fig2);
plotCarAssembly3D(corners, ax2, '', true, vp);   % vp passed
verifyTrue(testCase, isgraphics(ax2));
close(fig2);
end
