% dev_mr003_7dofsplit (3 Nov 2026): why is MR003 slower than MR002E in the 7-DOF autocross while faster in the QSS?
% 2 x 2: {MR002E geometry, MR003 geometry} x {MR002E layout (masses/K), MR003 layout}, full aero, ARB 233/0 (MR002E's
% near-best split) and the shipped 691/214; transient diagnostics per run.
warning('off', 'all'); root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
prep = @(c) prepCar(c);
E = carMR002Eref(); E.structure.compliance.model = 'rigid'; M = carMR003();
cars = {E, 'MR002E geom / MR002E layout'; setGeo(E, M.geometry.hpFront, M.geometry.hpRear), 'MR003 geom / MR002E layout'; ...
        setGeo(M, E.geometry.hpFront, E.geometry.hpRear), 'MR002E geom / MR003 layout'; M, 'MR003 geom / MR003 layout'};
arbs = [691 214; 233 0];
for a = 1:2
    for k = 1:4
        c = prep(cars{k, 1}); c.setup.arbFront_NmPerDeg = arbs(a, 1); c.setup.arbRear_NmPerDeg = arbs(a, 2);
        o = runEvent(c, 'Autocross', struct('model', 'transient', 'progress', @(f, m) [])); q = runEvent(c, 'Autocross', struct('progress', @(f, m) []));
        tr = o.res.transient; f = fieldnames(tr); s = '';
        for n = {'maxSteer_deg', 'maxYawRate_degps', 'maxSideslip_deg', 'maxRoll_deg', 'pathErrorRms_m', 'offTrack', 'steerSat_frac', 'gripCorrection'}
            if isfield(tr, n{1}) && isnumeric(tr.(n{1})) && isscalar(tr.(n{1})), s = [s sprintf(' %s %.3g', n{1}, tr.(n{1}))]; end %#ok<AGROW>
        end
        fprintf('ARB %3d/%3d %-30s 7-DOF %.3f  QSS %.3f |%s\n', arbs(a, :), cars{k, 2}, o.res.lap_time, q.res.lap_time, s);
        if a == 1 && k == 1, fprintf('  transient fields: %s\n', strjoin(f', ', ')); end
    end
end
fprintf('SPLIT DONE %s\n', datestr(now));
function c = prepCar(c)
c.powertrain.engine.redline_rpm = 14400; if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
c = aeroConfig(c, 'full'); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
function c = setGeo(c, hf, hr)
c.geometry.hpFront = hf; c.geometry.hpRear = hr;
c.geometry.wheelbaseBallJoint_mm = hr.lower.ballJoint0(1) - hf.lower.ballJoint0(1); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
