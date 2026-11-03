% dev_mmdgrid_probe (3 Nov 2026): low-speed trimmed-limit collapse in stage 1i - is the MMM grid range the cause?
warning('off', 'all');
base = carMR002Eref(); base.structure.compliance.model = 'rigid';
x = [0.49985 0.29939 296.95 1.6209 1759.8];
c = aeroConfig(base, 'full', struct('cop', x(1))); c.mass.useComponents = false; c.mass.frontFraction = x(1); c.mass.cgHeight_m = x(2);
c.mass.car_kg = x(3) - c.mass.driver_kg; c.geometry.wheelbase_m = x(4); c.chassis.torsionalStiffness_NmPerDeg = x(5);
c.setup.arbFront_NmPerDeg = 0; c.setup.arbRear_NmPerDeg = 469; cd_ = carDerive(c, 'standard');
for V = [9.79 10.4 15.8]
    dm = min(40, max(12, ceil(1.25 * rad2deg(c.geometry.wheelbase_m * 2 * 9.81 / V^2))));
    G = {struct('beta_deg', -2:1:10, 'delta_deg', linspace(-dm, 1, 14)), struct('beta_deg', -2:1:24, 'delta_deg', linspace(-dm, 1, 14)), ...
         struct('beta_deg', -2:1:10, 'delta_deg', linspace(-40, 1, 22)), struct('beta_deg', -10:1:10), struct('beta_deg', -2:2:10, 'delta_deg', linspace(-dm, 1, 10))};
    a = nan(1, numel(G)); t = a;
    for g = 1:numel(G), tic; m = yawMomentDiagram(cd_, V, G{g}); a(g) = m.ayMaxTrim_g; t(g) = toc; end
    fprintf('V %.2f dmax %d | onesided %.3f | beta24 %.3f | delta40 %.3f | full %.3f | coarse %.3f  (s %s)\n', V, dm, a, mat2str(round(t)));
end
