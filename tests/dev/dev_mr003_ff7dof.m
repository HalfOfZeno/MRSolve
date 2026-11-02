% dev_mr003_ff7dof (3 Nov 2026): front weight fraction scan in BOTH lap models, each point at its own best ARB split
% (7-DOF transient autocross and QSS autocross), MR003 car, full aero, mass scalars overridden (CG 308 mm, mass as MR003).
% env MR003_FF = comma list of front fractions handled by this job. ARB grid = registry bounds (front 0..700, rear 0..500).
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
ffs = str2double(strsplit(getenv('MR003_FF'), ','));
c0 = carMR003(); c0.powertrain.engine.redline_rpm = 14400; if isfield(c0.powertrain, 'control'), c0.powertrain = rmfield(c0.powertrain, 'control'); end
c0 = aeroConfig(c0, 'full'); P = massProperties(c0);
F = [0 233 467 700]; Rr = [0 250];
for ff = ffs
    T = nan(numel(F), numel(Rr)); Q = T;
    for i = 1:numel(F)
        for j = 1:numel(Rr)
            c = c0; c.mass.useComponents = false; c.mass.frontFraction = ff; c.mass.cgHeight_m = P.cgHeight_m; c.mass.car_kg = P.total_kg - c.mass.driver_kg;
            c.aero.CoP_front_frac = ff;                                     % neutral aero balance target follows the weight (aeroConfig rule)
            c.setup.arbFront_NmPerDeg = F(i); c.setup.arbRear_NmPerDeg = Rr(j); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
            try
                o = runEvent(c, 'Autocross', struct('model', 'transient', 'progress', @(f, m) [])); T(i, j) = o.res.lap_time;
                q = runEvent(c, 'Autocross', struct('progress', @(f, m) [])); Q(i, j) = q.res.lap_time;
            catch ME, fprintf('fail: %s\n', ME.message); end
        end
    end
    [t7, k7] = min(T(:)); [tq, kq] = min(Q(:));
    fprintf('FF %.3f  7-DOF best %.3f (ARB %g/%g)  QSS best %.3f (ARB %g/%g)\n', ff, t7, F(mod(k7 - 1, 4) + 1), Rr(ceil(k7 / 4)), tq, F(mod(kq - 1, 4) + 1), Rr(ceil(kq / 4)));
    save(fullfile(out, sprintf('ff7dof_%03d.mat', round(1000 * ff))), 'ff', 'F', 'Rr', 'T', 'Q');
end
fprintf('FF7DOF DONE %s\n', datestr(now));
