function p = mr003SurrogateEval(x, base, ctx, cfg)
%MR003SURROGATEEVAL One response-surface sample for MR003 step 1: points of
% the reference car with its mass scalars overridden to x = [frontFraction
% cgHeight_m totalMass_kg wheelbase_m K_NmPerDeg], once per aero config. For
% 'full' the CoP is set to the sample's front fraction (the neutral-balance
% TARGET), so the surface already contains the aero balance that goes with
% each mass layout.
p = nan(1, numel(cfg));
for q = 1:numel(cfg)
    try
        c = aeroConfig(base, cfg{q}, struct('cop', x(1)));
        c.mass.useComponents = false;
        c.mass.frontFraction = x(1); c.mass.cgHeight_m = x(2);
        c.mass.car_kg = x(3) - c.mass.driver_kg;
        c.geometry.wheelbase_m = x(4);
        c.chassis.torsionalStiffness_NmPerDeg = x(5);
        if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
        p(q) = eventPoints('points', c, ctx);
    catch
        p(q) = NaN;
    end
end
end
