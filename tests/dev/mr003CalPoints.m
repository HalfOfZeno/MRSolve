function [p, T] = mr003CalPoints(car, cfg, ctx)
%MR003CALPOINTS Event points of a car in each aero configuration on the CALIBRATED lap model (QSS events, lateral limit
% scaled to the car's own yaw-moment-diagram limit, lapsim/ayCalibration.m), 3 Nov 2026.
p = nan(1, numel(cfg)); T = cell(1, numel(cfg));
for q = 1:numel(cfg)
    c = aeroConfig(car, cfg{q}); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    if isfield(c.sim, 'ayScale'), c.sim = rmfield(c.sim, 'ayScale'); end
    c.sim.ayScale = ayCalibration(c);
    [p(q), info] = eventPoints('points', c, ctx); T{q} = info.times;
end
end
