% dev_mr003_margin7dof (3 Nov 2026): 7-DOF autocross with the driver's speed margin as a free variable (the transient
% driver chases margin x QSS speed; an over-rated QSS envelope makes a fixed 0.985 margin over-ambitious). Best margin per
% front weight = the "optimal driver" of the 7-DOF. env MR003_FF (one value), ARB 467/250 (7-DOF best in the ff scan).
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
ff = str2double(getenv('MR003_FF'));
c = carMR003(); c.powertrain.engine.redline_rpm = 14400; c = aeroConfig(c, 'full'); P = massProperties(c);
c.mass.useComponents = false; c.mass.frontFraction = ff; c.mass.cgHeight_m = P.cgHeight_m; c.mass.car_kg = P.total_kg - c.mass.driver_kg;
c.aero.CoP_front_frac = ff; c.setup.arbFront_NmPerDeg = 467; c.setup.arbRear_NmPerDeg = 250; if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
mg = [0.93 0.95 0.97 0.985 1.0]; T = nan(size(mg));
for k = 1:numel(mg)
    try, o = runEvent(c, 'Autocross', struct('model', 'transient', 'speedMargin', mg(k), 'progress', @(f, m) [])); T(k) = o.res.lap_time; catch ME, fprintf('fail %s\n', ME.message); end
    fprintf('FF %.3f margin %.3f : 7-DOF %.3f s\n', ff, mg(k), T(k));
end
[tb, i] = min(T); fprintf('FF %.3f BEST %.3f s at margin %.3f\n', ff, tb, mg(i)); save(fullfile(out, sprintf('margin7dof_%03d.mat', round(1000 * ff))), 'ff', 'mg', 'T');
