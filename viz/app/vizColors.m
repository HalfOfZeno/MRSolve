function c = vizColors()
%VIZCOLORS Semantic colours shared by every suite dashboard (theme-neutral).
c = struct();
c.front   = [0.25 0.55 0.95];      % front axle / FL-FR
c.rear    = [0.96 0.60 0.20];      % rear axle / RL-RR
c.frontR  = [0.55 0.75 1.00];      % right-side variants
c.rearR   = [1.00 0.80 0.55];
c.band    = [0.30 0.80 0.45];      % target band fill (use with FaceAlpha)
c.warn    = [0.95 0.30 0.30];
c.ok      = [0.30 0.80 0.45];
c.neutral = [0.55 0.58 0.65];
c.accent  = [0.22 0.85 0.78];
c.series  = [0.25 0.55 0.95; 0.96 0.60 0.20; 0.30 0.80 0.45; 0.78 0.42 0.95; 0.95 0.78 0.25; 0.22 0.85 0.78];
end
