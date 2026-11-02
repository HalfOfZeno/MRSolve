% dev_mr003_mmmff (3 Nov 2026): driver-free steady-state limit (yaw-moment diagram trimmed ay at 15 m/s) vs front weight,
% each front weight at its best ARB split over the registry grid - separates vehicle physics from the 7-DOF driver model.
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
c0 = carMR003(); c0.powertrain.engine.redline_rpm = 14400; c0 = aeroConfig(c0, 'full'); P = massProperties(c0);
ffs = [0.38 0.40 0.415 0.43 0.447 0.47]; F = [0 233 467 700]; Rr = [0 250 500];
A = nan(numel(ffs), numel(F), numel(Rr)); K = A;
for i = 1:numel(ffs)
    for a = 1:numel(F)
        for b = 1:numel(Rr)
            c = c0; c.mass.useComponents = false; c.mass.frontFraction = ffs(i); c.mass.cgHeight_m = P.cgHeight_m; c.mass.car_kg = P.total_kg - c.mass.driver_kg;
            c.aero.CoP_front_frac = ffs(i); c.setup.arbFront_NmPerDeg = F(a); c.setup.arbRear_NmPerDeg = Rr(b); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
            try, m = yawMomentDiagram(carDerive(c, 'standard'), 15); A(i, a, b) = m.ayMaxTrim_g; K(i, a, b) = m.understeerGradient_degPerG; catch, end
        end
    end
    Ai = squeeze(A(i, :, :)); [best, k] = max(Ai(:)); [a, b] = ind2sub(size(Ai), k);
    fprintf('FF %.3f  best trimmed ay %.4f g at ARB %g/%g (K %.2f deg/g)\n', ffs(i), best, F(a), Rr(b), K(i, a, b));
end
save(fullfile(out, 'mmm_ff.mat'), 'ffs', 'F', 'Rr', 'A', 'K'); fprintf('MMMFF DONE\n');
