function pal = vizPalette()
%VIZPALETTE Single source of truth for the project's visual language, so
%   the 3-D assembly plot, the animated GIFs, and the interactive app all
%   read as one consistent piece of software rather than three different
%   demos glued together - the same idea Lotus Shark / OptimumKinematics
%   apply (a fixed component-color convention you learn once and then read
%   at a glance in every view). Change a color here and it updates
%   everywhere that calls plotAssembly3D.m or uses this palette directly.
pal = struct();
pal.bg            = [0.071 0.078 0.094];   % window/figure background
pal.axesBg        = [0.071 0.078 0.094];   % plot background (matches bg - no visible "axes box")
pal.ground        = [0.114 0.125 0.145];   % ground-plane fill
pal.gridLine      = [1 1 1] * 0.22;        % ground-plane grid lines
pal.axisLine      = [1 1 1] * 0.55;        % axis tick/label color

pal.upperWishbone = [0.32 0.58 0.95];      % blue
pal.lowerWishbone = [0.96 0.60 0.20];      % amber (not red - red is reserved for warnings)
pal.upright       = [0.86 0.87 0.90];      % silver (kingpin line + ball-joint spheres)
pal.tieRod        = [0.78 0.42 0.95];      % violet
pal.pushrod       = [0.22 0.85 0.78];      % teal
pal.bellcrank     = [0.95 0.78 0.25];      % gold
pal.damper        = [0.40 0.90 0.55];      % green
pal.tire          = [0.145 0.155 0.175];   % dark rubber
pal.rim           = [0.62 0.65 0.70];      % rim highlight
pal.contactPatch  = [0.95 0.30 0.30];      % red - reserved for the contact patch + warnings

pal.text          = [0.90 0.91 0.94];
pal.textDim       = [0.62 0.66 0.74];
pal.accent        = [0.22 0.85 0.78];      % teal - primary UI accent (buttons, highlights)
pal.warn          = [0.98 0.42 0.38];      % warning red
pal.plotLine      = [0.32 0.62 0.98];      % 2-D metric-plot curve color
pal.plotMarker    = [0.98 0.55 0.20];      % 2-D metric-plot current-point marker
end
