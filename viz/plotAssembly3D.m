function plotAssembly3D(hp, pose, thetaBc, ax, showLegend, vp)
%PLOTASSEMBLY3D 3-D plot of one corner's wishbones, kingpin axis, tie rod,
%   wheel, and (if provided) pushrod/bellcrank/damper at a solved pose.
%
%   VISUAL LANGUAGE (see viz/vizPalette.m for the actual color values):
%   ball joints are shaded spheres (they are physically spherical
%   bearings), the tyre is a shaded 3-D cylinder using the SAME geometric
%   model as the packaging-clearance safety check
%   (metrics/computePackagingClearance.m - the picture and the numeric
%   check literally agree by construction), a ground-plane grid gives a
%   fixed visual reference for how far off the ground everything is, and
%   every link type (upper wishbone / lower wishbone / tie-rod / pushrod /
%   bellcrank / damper) keeps one consistent colour everywhere this
%   function is called - the static plot, the animated GIFs, and the
%   interactive app. This mirrors the fixed-colour-convention approach
%   used by commercial K&C tools (Lotus Shark, OptimumKinematics): learn
%   the palette once, then read any view at a glance.
%
%   The actual link/joint/tyre drawing is factored out to
%   viz/drawCornerLinkage.m, shared with viz/plotCarAssembly3D.m (the
%   multi-corner "whole car" view) so a single corner always looks
%   identical whether it's drawn alone or as part of the car.
%
%   vp (NEW, Round 8, OPTIONAL - every existing call site is unaffected by
%   omitting it): pass config/vehicleParams.m to also draw the placeholder
%   Side Impact Structure keep-out zone (viz/drawChassisEnvelope.m) in the
%   same scene - see that function's header for why this is useful for
%   chassis-design work specifically.
if nargin < 4 || isempty(ax)
    figure('Color', [0.071 0.078 0.094]); ax = axes;
end
if nargin < 3
    thetaBc = [];
end
if nargin < 5 || isempty(showLegend)
    showLegend = true;   % animateSweep.m passes false - rebuilding the legend
                          % every frame of a 100+-frame GIF is pure overhead
                          % for information that doesn't change frame to frame.
end
pal = vizPalette();
hold(ax, 'on'); axis(ax, 'equal');

%% ---- Ground plane (drawn first, so everything else sits on top) ----------
pts = [hp.upper.axisPoint; hp.lower.axisPoint; hp.tie.inner0; pose.UBJ; pose.LBJ; pose.TRO; ...
    pose.wheelCenter + hp.wheel.staticRadius; pose.wheelCenter - hp.wheel.staticRadius];
xMin = min(pts(:,1)) - 80; xMax = max(pts(:,1)) + 80;
yMin = min(pts(:,2)) - 80; yMax = max(pts(:,2)) + 80;
drawGroundPlane(ax, xMin, xMax, yMin, yMax, pal);

%% ---- World-origin reference (front-axle midpoint, ground plane) ----------
% Coordinate convention for this whole project: X = rearward+, Y =
% outboard+ (per-side sign), Z = up+, origin = midpoint of the front axle
% AT the ground plane (Z=0). Callers pass hardpoints already in this
% frame, so front-corner geometry sits near X=0 and rear-corner geometry
% sits at X = +wheelbase. Drawn as a normalized-unit caption (not a data
% marker) so it never distorts the auto-scaled axis limits on either
% corner's plot.
text(ax, 0.02, 0.10, 0, 'Origin: front-axle midpoint, ground plane', ...
    'Units', 'normalized', 'Color', pal.textDim, 'FontSize', 8, 'FontAngle', 'italic', ...
    'HandleVisibility', 'off');

%% ---- Corner geometry (wishbones/upright/tie-rod/wheel/actuation) ---------
drawCornerLinkage(ax, hp, pose, thetaBc, pal);

%% ---- Chassis structure keep-out zone (NEW, Round 8 - optional) -----------
if nargin >= 6 && ~isempty(vp)
    drawChassisEnvelope(ax, vp, pal);
end

%% ---- Legend (proxy handles - the real geometry lines use HandleVisibility
%      off so left/right wishbone legs, rim circles, etc. don't each add a
%      duplicate legend row). Skippable via showLegend=false for animation
%      frames, where rebuilding an identical legend 100+ times is wasted work.
if showLegend
    drawComponentLegend(ax, hp, thetaBc, pal);
end

%% ---- Lighting, axes styling -------------------------------------------------
light(ax, 'Position', [1 -1 2], 'Style', 'infinite');
light(ax, 'Position', [-1 1 1], 'Style', 'infinite', 'Color', [0.3 0.3 0.35]);
lighting(ax, 'gouraud');
material(ax, 'dull');

xlabel(ax, 'X (mm, rearward+)', 'Color', pal.axisLine);
ylabel(ax, 'Y (mm, outboard+)', 'Color', pal.axisLine);
zlabel(ax, 'Z (mm, up+)', 'Color', pal.axisLine);
title(ax, sprintf('%s %s corner  |  \\theta_L = %.1f^\\circ', hp.corner, hp.side, pose.thetaL), ...
    'Color', pal.text, 'FontWeight', 'bold');
ax.Color = pal.axesBg;
ax.XColor = pal.axisLine; ax.YColor = pal.axisLine; ax.ZColor = pal.axisLine;
ax.GridColor = pal.gridLine; ax.GridAlpha = 0.5;
grid(ax, 'on');
view(ax, 20, 20);
end
