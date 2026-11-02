function p = mr003SurrogateEvalCal(x, base, ctx, cfg)
%MR003SURROGATEEVALCAL One calibrated response-surface sample for MR003 step 1 (3 Nov 2026):
% x = [frontFraction cgHeight_m totalMass_kg wheelbase_m K_NmPerDeg arbFront_NmPerDeg arbRear_NmPerDeg];
% per aero config the QSS lateral limit is scaled to this car's yaw-moment-diagram limit (lapsim/ayCalibration.m), then
% the event points are scored (eventPoints). Full aero: CoP = the sample's front fraction (neutral-balance target).
p = nan(1, numel(cfg));
for q = 1:numel(cfg)
    try
        c = aeroConfig(base, cfg{q}, struct('cop', x(1)));
        c.mass.useComponents = false; c.mass.frontFraction = x(1); c.mass.cgHeight_m = x(2);
        c.mass.car_kg = x(3) - c.mass.driver_kg; c.geometry.wheelbase_m = x(4);
        c.chassis.torsionalStiffness_NmPerDeg = x(5); c.setup.arbFront_NmPerDeg = x(6); c.setup.arbRear_NmPerDeg = x(7);
        if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
        c.sim.ayScale = ayCalibration(c);
        p(q) = eventPoints('points', c, ctx);
    catch
        p(q) = NaN;
    end
end
end
