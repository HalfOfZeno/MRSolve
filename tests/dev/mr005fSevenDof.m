function Pt = mr005fSevenDof(c, ctx, Vc, Tmin)
%MR005FSEVENDOF (MR005-F) FS 2027 points on the 7-DOF transient (accel / skid / autocross; endurance by the autocross ratio),
% the realism method of dev_mr005_realism, as a function file for parfor
c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
[~, T] = mr003FsDirect(c, 'full', ctx, Vc, Tmin);
cf = bestArbMMM(aeroConfig(c, 'full')); Tt = T; ev = {'Acceleration', 'Skidpad', 'Autocross'};
for k = 1:3
    try, o = runEvent(cf, ev{k}, struct('model', 'transient', 'progress', @(f, m) [])); Tt(k) = o.res.lap_time; catch, end
end
Tt(4) = T(4) * Tt(3) / T(3); Pt = fsScore2027(Tt, Tmin);
end
