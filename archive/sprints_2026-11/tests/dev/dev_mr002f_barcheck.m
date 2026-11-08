% dev_mr002f_barcheck (5 Nov 2026): FS points of a corner pair at GIVEN anti-roll bars (no search) - separates the
% geometry from the bar search, whose compass steps stall (pair r90+r91 searched to [438 250], MR002E to [613 375]).
% env MR002F_FRONT, MR002F_REAR (solve files), MR002F_BARS = 'F1 R1; F2 R2' (N m/deg). Same path as mr005fScore 'fine'.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR002F');
car0 = applyFundamentals(mr005fAero(carMR002Eref()));
c0d = car0; if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
kw = [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm];
F = load(fullfile(out, getenv('MR002F_FRONT')), 'hp'); R = load(fullfile(out, getenv('MR002F_REAR')), 'hp');
car = matchSprings(mr005fSetFront(car0, F.hp, R.hp), kw);
Ls = load(fullfile(root, 'reports', 'MR003', 'stage1i_surface.mat')); J = load(fullfile(root, 'reports', 'MR003', 'stage1j.mat'), 'Tmin');
c = car; c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
c = aeroConfig(c, 'full'); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
B = str2num(getenv('MR002F_BARS')); %#ok<ST2NM>
for k = 1:size(B, 1)
    cb = c; cb.setup.arbFront_NmPerDeg = B(k, 1); cb.setup.arbRear_NmPerDeg = B(k, 2);
    if isfield(cb.sim, 'ayScale'), cb.sim = rmfield(cb.sim, 'ayScale'); end
    cb.sim.ayScale = ayCalibration(cb, Ls.Vc, @mmdOneSided); [~, in2] = eventPoints('points', cb, Ls.ctx);
    [P, per] = fsScore2027(in2.times, J.Tmin);
    fprintf('BARS %s: %.2f FS pts, per event %s, ayScale %.4f\n', mat2str(B(k, :)), P, mat2str(round(per, 2)), cb.sim.ayScale);
end
fprintf('BARCHECK DONE %s\n', datestr(now));
