% dev_mr005f_ktest (4 Nov 2026, MR005-F): does frame torsional stiffness pay, at EQUAL mass, on the QSS and on the 7-DOF,
% once the bars are re-solved for each K? Settles the handoff's QSS/7-DOF sign flip (there K and mass changed together) and
% sets the stage-3 K target. Suspension elastic roll stiffness of the final car: Kf + Kr ~ 1590 N m/deg (carDerive), so the
% suite's K >= 3 (Kf + Kr) gate would need ~4800 N m/deg vs design A's 1290.
% One run = one K, BOTH bar sets: 'qss' = mr003FsDirect's coarse bestArbMMM at Vc; 'mmm' = bestArbMMM defaults (fine grid,
% the bars the realism runs used). Same car otherwise: design A frame mass, MR004 rear, front from env.
% env MR005F_FRONT = 'A' or a file in reports/MR005F;  MR005F_K = N m/deg.  Writes reports/MR005F/ktest_<front>_<K>.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
o3 = fullfile(root, 'reports', 'MR003'); o5 = fullfile(root, 'reports', 'MR005'); out = fullfile(root, 'reports', 'MR005F');
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
fF = getenv('MR005F_FRONT'); if isempty(fF), fF = 'A'; end
K = str2double(getenv('MR005F_K'));
fprintf('MR005-F K test: front %s, K %.0f, %s\n', fF, K, datestr(now));
c = carMR005(struct('layoutPath', mr005fLayout()));                                           % design A frame: its mass and K
if strcmp(fF, 'A'), F = load(fullfile(o5, 'solve_front_car.mat')); else, F = load(fullfile(out, fF)); end
if isfile(fullfile(out, 'solve_rear_final.mat')), Rr = load(fullfile(out, 'solve_rear_final.mat')); else, Rr = load(fullfile(o5, 'solve_rear_MR004.mat')); end
c.geometry.hpFront = F.hp; c.geometry.hpRear = Rr.hp;
c.geometry.wheelbaseBallJoint_mm = Rr.hp.lower.ballJoint0(1) - F.hp.lower.ballJoint0(1);
c.chassis.torsionalStiffness_NmPerDeg = K;
c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
c = mr005fAero(c);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
res = struct();
for bs = {'qss', 'mmm'}
    cf = aeroConfig(c, 'full'); if isfield(cf, 'derived'), cf = rmfield(cf, 'derived'); end
    if strcmp(bs{1}, 'qss'), cf = bestArbMMM(cf, [], [], unique(Vc([1 end])), struct('coarse', true)); else, cf = bestArbMMM(cf); end
    A = [cf.setup.arbFront_NmPerDeg, cf.setup.arbRear_NmPerDeg];
    cq = cf; cq.sim.ayScale = ayCalibration(cq, Vc, @mmdOneSided);
    [~, info] = eventPoints('points', cq, ctx); T = info.times; Pq = fsScore2027(T, Tmin);
    Tt = T; ev = {'Acceleration', 'Skidpad', 'Autocross'};
    for k = 1:3
        t0 = tic;
        try, o = runEvent(cf, ev{k}, struct('model', 'transient', 'progress', @(f, m) [])); Tt(k) = o.res.lap_time;
        catch err, fprintf('%s transient failed: %s\n', ev{k}, err.message); end
        fprintf('  [%s] %-12s QSS %.3f s, 7-DOF %.3f s (%.0f s)\n', bs{1}, ev{k}, T(k), Tt(k), toc(t0));
    end
    Tt(4) = T(4) * Tt(3) / T(3); Pt = fsScore2027(Tt, Tmin);
    fprintf('K %.0f bars %s %s: QSS %.2f pts | 7-DOF %.2f pts\n', K, bs{1}, mat2str(A, 4), mean(Pq), mean(Pt));
    res.(bs{1}) = struct('A', A, 'T', T, 'Tt', Tt, 'Pq', mean(Pq), 'Pt', mean(Pt));
end
[~, base] = fileparts(fF);
save(fullfile(out, sprintf('ktest_%s_%d.mat', base, round(K))), 'res', 'K', 'fF');
fprintf('KTEST DONE %s\n', datestr(now));
