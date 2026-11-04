function y = mr003SurrogateEvalTimes(x, base, ctx, aF, aR, Vc, arbFix)
%MR003SURROGATEEVALTIMES One step-1 sample for the FULL-AERO MR003 (3 Nov 2026, objective = FS Alpe Adria + full aero).
% Returns EVENT TIMES, not points, so any rulebook's scoring is applied afterwards without re-simulating:
%   y = [T_accel T_skidpad T_autocross T_endurance  ayMMM15_g  arbF arbR]
% x = [frontFraction cgHeight_m totalMass_kg wheelbase_m K_NmPerDeg]; CoP = x(1) (neutral-balance target).
% ARB pair: bestArbMMM, max of the MIN trimmed limit at the lowest / highest calibration speeds (coarse search grid). QSS lateral limit calibrated to the MMM at the speeds Vc
% (vector: k(V) held flat outside, lapsim/build_ggv.m) - the aero car's grip ratio changes with speed.
y = nan(1, 7);
try
    c = aeroConfig(base, 'full', struct('cop', x(1)));
    c.mass.useComponents = false; c.mass.frontFraction = x(1); c.mass.cgHeight_m = x(2);
    c.mass.car_kg = x(3) - c.mass.driver_kg; c.geometry.wheelbase_m = x(4);
    c.chassis.torsionalStiffness_NmPerDeg = x(5);
    if numel(x) >= 7, c.geometry.trackFront_m = x(6); c.geometry.trackRear_m = x(7); end   % MR005-F: tracks free (FS T 2.9.2 held by the box)
    if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    if nargin >= 7 && ~isempty(arbFix)          % try 4: one fixed bar pair for every sample (smooth response); bars re-solved per car later
        c.setup.arbFront_NmPerDeg = arbFix(1); c.setup.arbRear_NmPerDeg = arbFix(2);
        m = yawMomentDiagram(carDerive(c, 'standard'), Vc(end), mmdOneSided(c, Vc(end))); ia = struct('ayMMM_g', m.ayMaxTrim_g);
    else
        [c, ia] = bestArbMMM(c, aF, aR, unique(Vc([1 end])), struct('coarse', true));   % bars good at both ends of the cornering-speed range
    end
    c.sim.ayScale = ayCalibration(c, Vc, @mmdOneSided);
    [~, info] = eventPoints('points', c, ctx);
    y = [info.times, ia.ayMMM_g, c.setup.arbFront_NmPerDeg, c.setup.arbRear_NmPerDeg];
catch
end
end
