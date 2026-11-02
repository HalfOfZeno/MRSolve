% dev_mr003_arb7dof (3 Nov 2026): 7-DOF transient autocross vs ARB front/rear split, for MR002E and MR003 (env MR003_CAR),
% full aero, rigid links, limiter 14,400, ideal slip. Grid = the registry bounds of setup.arbFront/Rear_NmPerDeg (carRegistry).
% Purpose: the stage-3 7-DOF comparison ran both cars on the MR001-tuned ARBs (691 / 214); judge each on its own best split.
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
which = getenv('MR003_CAR');
switch which
    case 'MR002E', c = carMR002Eref(); c.structure.compliance.model = 'rigid';
    otherwise, c = carMR003();
end
c.powertrain.engine.redline_rpm = 14400; if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
c = aeroConfig(c, 'full');
R = carRegistry(); lbF = R.lo(strcmp(R.path, 'setup.arbFront_NmPerDeg')); ubF = R.hi(strcmp(R.path, 'setup.arbFront_NmPerDeg'));
lbR = R.lo(strcmp(R.path, 'setup.arbRear_NmPerDeg')); ubR = R.hi(strcmp(R.path, 'setup.arbRear_NmPerDeg'));
F = linspace(lbF, ubF, 4); Rr = linspace(lbR, ubR, 3);
T = nan(numel(F), numel(Rr)); Q = T;
for i = 1:numel(F)
    for j = 1:numel(Rr)
        cc = c; cc.setup.arbFront_NmPerDeg = F(i); cc.setup.arbRear_NmPerDeg = Rr(j); if isfield(cc, 'derived'), cc = rmfield(cc, 'derived'); end
        try
            o = runEvent(cc, 'Autocross', struct('model', 'transient', 'progress', @(f, m) [])); T(i, j) = o.res.lap_time;
            q = runEvent(cc, 'Autocross', struct('progress', @(f, m) [])); Q(i, j) = q.res.lap_time;
        catch ME, fprintf('fail %g/%g: %s\n', F(i), Rr(j), ME.message); end
        fprintf('%s ARB F %5.0f R %5.0f : 7-DOF %.3f s  QSS %.3f s\n', which, F(i), Rr(j), T(i, j), Q(i, j));
    end
end
[tb, k] = min(T(:)); [i, j] = ind2sub(size(T), k);
fprintf('%s BEST 7-DOF %.3f s at ARB F %.0f R %.0f (QSS there %.3f)\n', which, tb, F(i), Rr(j), Q(i, j));
save(fullfile(out, sprintf('arb7dof_%s.mat', which)), 'F', 'Rr', 'T', 'Q');
fprintf('ARB7DOF DONE %s\n', datestr(now));
