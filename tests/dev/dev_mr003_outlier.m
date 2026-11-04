% dev_mr003_outlier (4 Nov 2026): why MR003 v3's front_car + rear_generic combo scored 243.7 FS points when its neighbours
% scored ~351. Re-scores that combo and its neighbour with the per-event breakdown (mr003FsDirect: times, ARBs, points).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); o3 = fullfile(root, 'reports', 'MR003');
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
car0 = carMR003(struct('geometry', false, 'layout', 'MR003_layout.mat'));
combos = {'car', 'generic'; 'generic', 'generic'; 'car', 'car'};
for k = 1:size(combos, 1)
    F = load(fullfile(o3, sprintf('solve_front_%s.mat', combos{k, 1}))); R = load(fullfile(o3, sprintf('solve_rear_%s.mat', combos{k, 2})));
    c = car0; c.geometry.hpFront = F.hp; c.geometry.hpRear = R.hp;
    c.geometry.wheelbaseBallJoint_mm = R.hp.lower.ballJoint0(1) - F.hp.lower.ballJoint0(1);
    c.structure.compliance.model = 'rigid'; c.powertrain.engine.redline_rpm = 14400;   % = the stage-3 rigLim prep
    if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
    if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    try
        [P, T, A, per] = mr003FsDirect(c, 'full', ctx, Vc, Tmin);
        fprintf('front %-8s rear %-8s: %.2f pts | times %s | ARB F/R %s | per event %s\n', combos{k, :}, mean(P), mat2str(T, 5), mat2str(A, 4), mat2str(per, 4));
    catch err
        fprintf('front %-8s rear %-8s: FAILED %s\n', combos{k, :}, err.message);
    end
end
fprintf('OUTLIER DONE %s\n', datestr(now));
