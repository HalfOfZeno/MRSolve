% dev_mr005_diag (4 Nov 2026): why does MR002E + the built-up unsprung model score 207.9 on the direct scorer when the
% MR005 station candidates on the same base car score 347-349? Per-event points, times, bars and the grip calibration.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003');
L = load(fullfile(o3, 'stage1i_surface.mat'), 'ctx', 'Vc'); J = load(fullfile(o3, 'stage1j.mat'), 'Tmin');
c = applyUnsprungModel(carMR002Eref()); c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
ca = aeroConfig(c, 'full'); if isfield(ca, 'derived'), ca = rmfield(ca, 'derived'); end
cb = bestArbMMM(ca, [], [], unique(L.Vc([1 end])), struct('coarse', true)); fprintf('bars %s\n', mat2str(round([cb.setup.arbFront_NmPerDeg cb.setup.arbRear_NmPerDeg])));
k = ayCalibration(cb, L.Vc, @mmdOneSided); fprintf('ayScale %s at Vc %s\n', mat2str(k, 4), mat2str(L.Vc, 4));
cb.sim.ayScale = k; [~, info] = eventPoints('points', cb, L.ctx); T = info.times; [P, per] = fsScore2027(T, J.Tmin);
fprintf('MR002E + unsprung: times %s -> %.2f %s\n', mat2str(T, 5), P, mat2str(per, 4));
% same car, the MR002E-as-designed bar pair (438 / 250) - is it the bar choice?
c2 = ca; c2.setup.arbFront_NmPerDeg = 438; c2.setup.arbRear_NmPerDeg = 250; k2 = ayCalibration(c2, L.Vc, @mmdOneSided); c2.sim.ayScale = k2;
[~, i2] = eventPoints('points', c2, L.ctx); [P2, per2] = fsScore2027(i2.times, J.Tmin);
fprintf('with bars 438/250: ayScale %s, times %s -> %.2f %s\n', mat2str(k2, 4), mat2str(i2.times, 5), P2, mat2str(per2, 4));
d = carDerive(c); fprintf('LLTD %.3f, rideFreq %.2f / %.2f Hz, wheel rates %.1f / %.1f N/mm, unsprung %s kg\n', d.derived.LLTD_front, d.derived.rideFreqFront_Hz, d.derived.rideFreqRear_Hz, d.derived.wheelRateFront_Npmm, d.derived.wheelRateRear_Npmm, mat2str(round(c.mass.unsprungPerCorner_kg, 2)));
fprintf('DIAG DONE %s\n', datestr(now));
