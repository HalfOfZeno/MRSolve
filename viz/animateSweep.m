function gifPath = animateSweep(hp, sweep, outPath, varargin)
%ANIMATESWEEP Render an animated GIF of the suspension assembly moving
%   through its wheel-travel sweep (bump <-> droop, ping-pong looped), for
%   sharing/reviewing alongside the static plots. The camera/axis limits
%   are held fixed (computeSweepBounds) so the motion reads as a rigid body
%   moving, not the view rescaling every frame. A step the solver flagged
%   as non-converged (over-articulated) is marked in the palette's warning
%   color in the frame title, so the animation itself shows exactly where
%   the linkage runs out of travel - the same information as the
%   "Non-converged / singular steps" subplot in plotSweepMetrics, but seen
%   on the mechanism itself.
%
%   Uses the same vizPalette.m / plotAssembly3D.m visual language as the
%   static plots and the interactive app - this function does NOT override
%   any of plotAssembly3D's per-frame styling (ground plane, lighting,
%   materials, axis colors); it only sets the figure chrome and appends
%   the over-articulation tag to the title plotAssembly3D already drew.
%
%   Name-value options:
%     'FrameDelay' - seconds per frame in the GIF (default 0.05)
%     'Stride'     - use every Nth sweep step (default 1 = every step)
%     'Resolution' - [width height] in pixels (default [960 760], up from
%                    the previous [640 520] for a crisper GIF)
p = inputParser;
p.addParameter('FrameDelay', 0.05);
p.addParameter('Stride', 1);
p.addParameter('Resolution', [960 760]);
p.parse(varargin{:});
opts = p.Results;

pal = vizPalette();
lims = computeSweepBounds(hp, sweep);

fig = figure('Visible', 'off', 'Position', [100 100 opts.Resolution(1) opts.Resolution(2)], 'Color', pal.bg);
ax = axes(fig);

baseIdx = 1:opts.Stride:numel(sweep.thetaL);
idxList = [baseIdx, fliplr(baseIdx)];   % bump -> droop -> bump, loops cleanly

for k = 1:numel(idxList)
    idx = idxList(k);
    cla(ax);
    plotAssembly3D(hp, sweep.pose{idx}, sweep.thetaBc(idx), ax, false);   % legend skipped per-frame - see plotAssembly3D.m
    axis(ax, lims);
    ttl = get(get(ax, 'Title'), 'String');
    if ~sweep.converged(idx)
        title(ax, [ttl '   [OVER-ARTICULATED]'], 'Color', pal.warn, 'FontWeight', 'bold');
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
