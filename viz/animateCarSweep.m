function gifPath = animateCarSweep(hpFrontL, hpRearL, vp, ayGVec, outPath, viewMode, varargin)
%ANIMATECARSWEEP Render an animated GIF of the whole car (or one axle)
%   rolling through a lateral-g sweep (ping-pong looped), using
%   core/runLateralGSweep.m + viz/plotCarAssembly3D.m - the whole-car
%   analogue of viz/animateSweep.m (one corner's bump/droop GIF).
%
%   viewMode: 'all4' (default), 'front2', or 'rear2' - which corners to
%   draw, matching CarDynamicsExplorerApp.m's view-mode options.
%
%   Name-value options: 'FrameDelay' (default 0.08), 'Resolution'
%   (default [900 700]).
%
%   SCOPE: see core/runLateralGSweep.m's header before trusting this
%   animation - it shows body roll response only, not the car steering.
if nargin < 6 || isempty(viewMode)
    viewMode = 'all4';
end
p = inputParser;
p.addParameter('FrameDelay', 0.08);
p.addParameter('Resolution', [900 700]);
p.parse(varargin{:});
opts = p.Results;

pal = vizPalette();
csweep = runLateralGSweep(hpFrontL, hpRearL, vp, ayGVec);
hpFrontR = mirrorHardpoints(hpFrontL);
hpRearR  = mirrorHardpoints(hpRearL);

% Fixed camera/axis limits across every frame (same rationale as
% computeSweepBounds.m): compute the bounding box across the WHOLE sweep so
% the car doesn't appear to rescale frame to frame.
allPts = [];
n = numel(ayGVec);
for i = 1:n
    corners = buildCorners(csweep, i, hpFrontL, hpFrontR, hpRearL, hpRearR, viewMode);
    names = fieldnames(corners);
    for k = 1:numel(names)
        c = corners.(names{k});
        allPts = [allPts; c.pose.UBJ; c.pose.LBJ; c.pose.TRO; ...
            c.pose.wheelCenter + c.hp.wheel.staticRadius; c.pose.wheelCenter - c.hp.wheel.staticRadius]; %#ok<AGROW>
    end
end
lo = min(allPts, [], 1) - 200; hi = max(allPts, [], 1) + 200;
lims = [lo(1) hi(1) lo(2) hi(2) 0 hi(3)];

fig = figure('Visible', 'off', 'Position', [100 100 opts.Resolution(1) opts.Resolution(2)], 'Color', pal.bg);
ax = axes(fig);

idxList = [1:n, n-1:-1:1];   % ping-pong: -ayGmax -> +ayGmax -> -ayGmax
for k = 1:numel(idxList)
    idx = idxList(k);
    cla(ax);
    corners = buildCorners(csweep, idx, hpFrontL, hpFrontR, hpRearL, hpRearR, viewMode);
    ttl = sprintf('a_y = %.2f g   |   roll = %.2f deg', csweep.ayG(idx), csweep.rollAngleDeg(idx));
    plotCarAssembly3D(corners, ax, ttl, false);
    axis(ax, lims);
    if ~csweep.convergedAll(idx)
        oldTtl = get(get(ax, 'Title'), 'String');
        title(ax, [oldTtl '   [NOT CONVERGED]'], 'Color', pal.warn, 'FontWeight', 'bold');
    end
    drawnow;
    frame = getframe(fig);
    [imind, cm] = rgb2ind(frame2im(frame), 256);
    if k == 1
        imwrite(imind, cm, outPath, 'gif', 'LoopCount', Inf, 'DelayTime', opts.FrameDelay);
    else
        imwrite(imind, cm, outPath, 'gif', 'WriteMode', 'append', 'DelayTime', opts.FrameDelay);
    end
end
close(fig);
gifPath = outPath;
end

function corners = buildCorners(csweep, idx, hpFrontL, hpFrontR, hpRearL, hpRearR, viewMode)
cFL = struct('hp', hpFrontL, 'pose', csweep.poseFL{idx}, 'thetaBc', csweep.thetaBcFL(idx));
cFR = struct('hp', hpFrontR, 'pose', csweep.poseFR{idx}, 'thetaBc', csweep.thetaBcFR(idx));
cRL = struct('hp', hpRearL,  'pose', csweep.poseRL{idx}, 'thetaBc', csweep.thetaBcRL(idx));
cRR = struct('hp', hpRearR,  'pose', csweep.poseRR{idx}, 'thetaBc', csweep.thetaBcRR(idx));
corners = struct();
switch viewMode
    case 'all4'
        corners.FL = cFL; corners.FR = cFR; corners.RL = cRL; corners.RR = cRR;
    case 'front2'
        corners.FL = cFL; corners.FR = cFR;
    case 'rear2'
        corners.RL = cRL; corners.RR = cRR;
    otherwise
        error('animateCarSweep:badViewMode', 'Unknown viewMode "%s" - use all4, front2, or rear2.', viewMode);
end
end
