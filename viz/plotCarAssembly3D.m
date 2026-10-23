function plotCarAssembly3D(corners, ax, titleStr, showLegend, vp)
%PLOTCARASSEMBLY3D "Whole car" 3-D view: draws any subset of {FL, FR, RL,
%   RR} corners together in ONE scene sharing a single ground plane,
%   lighting, legend, and axis styling - use it for a 2-wheel (one axle)
%   or 4-wheel (both axles) view, driven by whatever solved poses you pass
%   in (e.g. core/runLateralGSweep.m's per-ayG output).
%
%   Because config/frontHardpoints.m and config/rearHardpoints.m are
%   already expressed in ONE shared car-frame (origin = front-axle
%   midpoint at ground level - see the note in viz/plotAssembly3D.m), and
%   config/mirrorHardpoints.m only negates Y, every corner's hardpoints and
%   solved pose can be plotted directly into the same axes with no extra
%   offset math - "assembling the car" is really just "draw every corner
%   present, once, into a shared scene."
%
%   corners: struct with any of these fields present (others omitted -
%   that's what makes a 2-wheel view just "don't pass RL/RR"):
%     corners.FL = struct('hp', hp, 'pose', pose, 'thetaBc', thetaBc)
%     corners.FR, corners.RL, corners.RR - same shape
%   ax        : axes/uiaxes to draw into (created if omitted)
%   titleStr  : optional title (default: lists which corners are shown)
%   showLegend: default true
%   vp        : (NEW, Round 8, OPTIONAL - every existing call site is
%               unaffected by omitting it) pass config/vehicleParams.m to
%               also draw the placeholder Side Impact Structure keep-out
%               zone (viz/drawChassisEnvelope.m) in the same scene.
if nargin < 2 || isempty(ax)
    figure('Color', [0.071 0.078 0.094]); ax = axes;
end
if nargin < 4 || isempty(showLegend)
    showLegend = true;
end

names = {'FL', 'FR', 'RL', 'RR'};
present = {};
for i = 1:numel(names)
    n = names{i};
    if isfield(corners, n) && ~isempty(corners.(n))
        present{end+1} = n; %#ok<AGROW>
    end
end
if isempty(present)
    error('plotCarAssembly3D:noCorners', 'corners struct has none of FL/FR/RL/RR populated - nothing to draw.');
end
if nargin < 3 || isempty(titleStr)
    labelMap = struct('FL', 'Front-Left', 'FR', 'Front-Right', 'RL', 'Rear-Left', 'RR', 'Rear-Right');
    titleStr = strjoin(cellfun(@(n) labelMap.(n), present, 'UniformOutput', false), ' + ');
end

pal = vizPalette();
hold(ax, 'on'); axis(ax, 'equal');

%% ---- One shared ground plane, sized to every corner present --------------
allPts = [];
for i = 1:numel(present)
    c = corners.(present{i});
    allPts = [allPts; c.hp.upper.axisPoint; c.hp.lower.axisPoint; c.hp.tie.inner0; ...
        c.pose.UBJ; c.pose.LBJ; c.pose.TRO; ...
        c.pose.wheelCenter + c.hp.wheel.staticRadius; c.pose.wheelCenter - c.hp.wheel.staticRadius]; %#ok<AGROW>
end
xMin = min(allPts(:,1)) - 150; xMax = max(allPts(:,1)) + 150;
yMin = min(allPts(:,2)) - 150; yMax = max(allPts(:,2)) + 150;
drawGroundPlane(ax, xMin, xMax, yMin, yMax, pal);

text(ax, 0.02, 0.06, 0, 'Origin: front-axle midpoint, ground plane', ...
    'Units', 'normalized', 'Color', pal.textDim, 'FontSize', 8, 'FontAngle', 'italic', ...
    'HandleVisibility', 'off');

%% ---- Chassis footprint outline (contact-patch quadrilateral / line) ------
% A simple visual anchor for "this is one car", not a structural model -
% connects whichever contact patches are present, at ground level.
cpByName = struct();
for i = 1:numel(present)
    c = corners.(present{i});
    cp = c.pose.wheelCenter; cp(3) = 0;
    cpByName.(present{i}) = cp;
end
drawOrder = {'FL', 'FR', 'RR', 'RL', 'FL'};
drawOrder = drawOrder(isfield(cpByName, drawOrder));
if numel(drawOrder) >= 2
    pts = cell2mat(cellfun(@(n) cpByName.(n)(:)', drawOrder, 'UniformOutput', false)');
    plot3(ax, pts(:,1), pts(:,2), pts(:,3), '--', 'Color', pal.axisLine, 'LineWidth', 1, 'HandleVisibility', 'off');
end

%% ---- Draw every corner present --------------------------------------------
for i = 1:numel(present)
    c = corners.(present{i});
    drawCornerLinkage(ax, c.hp, c.pose, c.thetaBc, pal);
end

%% ---- Chassis structure keep-out zone (NEW, Round 8 - optional) -----------
if nargin >= 5 && ~isempty(vp)
    drawChassisEnvelope(ax, vp, pal);
end

if showLegend
    firstHp = corners.(present{1}).hp;
    firstThetaBc = corners.(present{1}).thetaBc;
    drawComponentLegend(ax, firstHp, firstThetaBc, pal);
end

%% ---- Lighting, axes styling -------------------------------------------------
light(ax, 'Position', [1 -1 2], 'Style', 'infinite');
light(ax, 'Position', [-1 1 1], 'Style', 'infinite', 'Color', [0.3 0.3 0.35]);
lighting(ax, 'gouraud');
material(ax, 'dull');

xlabel(ax, 'X (mm, rearward+)', 'Color', pal.axisLine);
ylabel(ax, 'Y (mm, outboard+)', 'Color', pal.axisLine);
zlabel(ax, 'Z (mm, up+)', 'Color', pal.axisLine);
title(ax, titleStr, 'Color', pal.text, 'FontWeight', 'bold');
ax.Color = pal.axesBg;
ax.XColor = pal.axisLine; ax.YColor = pal.axisLine; ax.ZColor = pal.axisLine;
ax.GridColor = pal.gridLine; ax.GridAlpha = 0.5;
grid(ax, 'on');
view(ax, 25, 20);
end
