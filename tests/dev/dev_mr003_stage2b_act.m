% dev_mr003_stage2b_act (4 Nov 2026): re-solve ONLY the front actuation (rocker / damper / pushrod) of both front corner
% solves with the bracket-reach Z bands (car.chassis.actuationPointZFront_mm); wishbones / tie rod are held at their solved
% values, so the v2 frame pickups do not move. Backs up the old files as solve_front_<tag>_v2act0.mat.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
car = carMR003(struct('geometry', false, 'layout', 'MR003_layout.mat'));
disp(car.chassis.actuationBoxFront_mm); disp(car.chassis.actuationPointZFront_mm);
rp = rankedParams(car, 'front'); prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
for tag = {'generic', 'car'}
    f = fullfile(out, sprintf('solve_front_%s.mat', tag{1})); L = load(f);
    copyfile(f, fullfile(out, sprintf('solve_front_%s_v2act0.mat', tag{1})));
    c2 = car; c2.geometry.hpFront = L.hp;
    [hp, RR] = optimizeCornerRanked(c2, 'front', struct('seed', 'car', 'nStarts', 16, 'stages', 'actuation', 'rng', 11, 'progress', prog));
    c1 = hpToCorner(hp, rp, 'front'); [d1, g1] = evaluateCornerR(c1, rp);
    fprintf('%s: feasible %d gMax %.3g | pivot Z %.1f %.1f damper eye Z %.1f\n', tag{1}, RR.feasible, RR.gMax, RR.corner.rocker.p1(3), RR.corner.rocker.p2(3), RR.corner.damper.chassis(3));
    disp(RR.actuationStages);
    try, fprintf('wishbone points unchanged: %d\n', isequal(rmfield_safe(L.hp), rmfield_safe(hp))); catch, end
    d0 = L.d0; axle = 'front'; seed = tag{1}; ns = L.ns; RR.cornerStages = L.RR.cornerStages;
    save(f, 'hp', 'RR', 'd0', 'd1', 'g1', 'axle', 'seed', 'ns');
end
fprintf('S2B DONE %s\n', datestr(now));
function s = rmfield_safe(s)
fn = fieldnames(s); keep = ~contains(lower(fn), {'rocker', 'pushrod', 'damper', 'pr', 'bc', 'dc'});
s = rmfield(s, fn(~keep));
end
