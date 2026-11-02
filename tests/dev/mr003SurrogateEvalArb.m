function p = mr003SurrogateEvalArb(x, base, ctx, cfg, aF, aR)
%MR003SURROGATEEVALARB Calibrated MR003 step-1 sample with the anti-roll bars solved INSIDE each sample (3 Nov 2026).
% x = [frontFraction cgHeight_m totalMass_kg wheelbase_m K_NmPerDeg]. Per aero config the ARB pair is set to the one that
% maximises the yaw-moment-diagram trimmed lateral limit (Milliken RCVD ch. 8: the steady-state limit is the setup
% objective; Smith, Tune to Win ch. 6: bars set the roll-stiffness split), found by a bounded compass search on the
% normalised ARB box. The QSS lateral limit is then scaled to that MMM limit (ayCalibration) and the events scored.
% Why: with ARB as surrogate dimensions (stage 1f) the response has cliffs (a 34 %-front car with a stiff rear bar trims at
% 0.84 g vs 1.34 g QSS), so a quadratic cannot fit it (hold-out R2 0.32). Every layout should be judged at its own setup.
p = nan(1, numel(cfg));
for q = 1:numel(cfg)
    try
        c = aeroConfig(base, cfg{q}, struct('cop', x(1)));
        c.mass.useComponents = false; c.mass.frontFraction = x(1); c.mass.cgHeight_m = x(2);
        c.mass.car_kg = x(3) - c.mass.driver_kg; c.geometry.wheelbase_m = x(4);
        c.chassis.torsionalStiffness_NmPerDeg = x(5);
        if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
        c = bestArbMMM(c, aF, aR);
        c.sim.ayScale = ayCalibration(c, 15, mmdOneSided(c, 15));
        p(q) = eventPoints('points', c, ctx);
    catch
        p(q) = NaN;
    end
end
end

