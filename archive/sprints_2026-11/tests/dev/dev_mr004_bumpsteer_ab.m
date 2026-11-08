% dev_mr004_bumpsteer_ab (4 Nov 2026): is MR004's bump-steer-first front worth it? Same car (MR004 mass / unsprung model /
% stations), two fronts: A = MR004's bump steer held at 0.02 deg (roll centre ~120 mm, the high-rack trade), B = MR003 v3's
% front (bump steer 0.73 deg RMS, roll centre 77 mm). The QSS lap sim cannot see toe; the 7-DOF transient carries toe vs
% travel (transientBuildModel toeTab) - so the trade is priced on both. Prints FS points and the autocross times.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003'); out = fullfile(root, 'reports', 'MR004');
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
prep = @prepCar;
cA = carMR004(struct('frame', false)); F3 = load(fullfile(o3, 'solve_front_generic.mat'));
cB = cA; cB.geometry.hpFront = F3.hp; cB.geometry.wheelbaseBallJoint_mm = cB.geometry.hpRear.lower.ballJoint0(1) - F3.hp.lower.ballJoint0(1);
names = {'A: MR004 front (bump steer first)', 'B: MR003 v3 front'}; cars = {cA, cB}; Rs = struct();
for k = 1:2
    c = cars{k};
    [P, T] = mr003FsDirect(prep(c), 'full', ctx, Vc, Tmin);
    t0 = tic; tr = NaN;
    try
        cf = bestArbMMM(aeroConfig(prep(c), 'full')); o = runEvent(cf, 'Autocross', struct('model', 'transient', 'progress', @(f, m) [])); tr = o.res.lap_time;
    catch err
        fprintf('transient failed: %s\n', err.message);
    end
    fprintf('%-36s QSS %.2f pts, autocross QSS %.3f s | 7-DOF autocross %.3f s (%+.2f %%) (%.0f s)\n', names{k}, mean(P), T(3), tr, 100 * (tr / T(3) - 1), toc(t0));
    Rs(k).P = mean(P); Rs(k).T = T; Rs(k).tr = tr;
end
fprintf('A - B: QSS %+.2f pts, 7-DOF autocross %+.3f s\n', Rs(1).P - Rs(2).P, Rs(1).tr - Rs(2).tr);
save(fullfile(out, 'bumpsteer_ab.mat'), 'Rs', 'names');
fprintf('AB DONE %s\n', datestr(now));

function c = prepCar(c)
% = dev_mr004_stage3's rigLim: rigid links, the scoring redline, no launch / traction control, re-derive
c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
