% dev_mr003_7dofdiag (3 Nov 2026): where does the 7-DOF lose time with more front weight? steer saturation, path error,
% sideslip, front/rear slip angles, per front weight (env MR003_FF), ARB 467/250, margin 0.985.
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
ff = str2double(getenv('MR003_FF'));
c = carMR003(); c.powertrain.engine.redline_rpm = 14400; c = aeroConfig(c, 'full'); P = massProperties(c);
c.mass.useComponents = false; c.mass.frontFraction = ff; c.mass.cgHeight_m = P.cgHeight_m; c.mass.car_kg = P.total_kg - c.mass.driver_kg;
c.aero.CoP_front_frac = ff; c.setup.arbFront_NmPerDeg = 467; c.setup.arbRear_NmPerDeg = 250; if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
o = runEvent(c, 'Autocross', struct('model', 'transient', 'progress', @(f, m) [])); tr = o.res.transient;
q = runEvent(c, 'Autocross', struct('progress', @(f, m) []));
d = abs(tr.delta_deg); sat = mean(tr.steerSat(:) > 0);
a = tr.alpha_deg; aF = mean(abs(a(:, 1:2)), 2); aR = mean(abs(a(:, 3:4)), 2);
fprintf('FF %.3f: 7-DOF %.3f  QSS %.3f | steer max %.1f deg, saturated %.1f %% of time | e_lat rms %.3f max %.3f m | beta max %.1f | alphaF/alphaR p95 %.1f / %.1f deg\n', ...
    ff, o.res.lap_time, q.res.lap_time, max(d), 100 * sat, rms(tr.e_lat), max(abs(tr.e_lat)), max(abs(tr.beta_deg)), prctile(aF, 95), prctile(aR, 95));
if isfield(tr, 'summary'), disp(tr.summary); end
V = tr.V(:); Vq = interp1(q.res.s(:), q.res.V(:), tr.s(:), 'linear', 'extrap'); slow = Vq - V;
fprintf('  speed deficit vs QSS: mean %.2f m/s; at steer-saturated samples %.2f m/s\n', mean(slow), mean(slow(tr.steerSat(:) > 0)));
