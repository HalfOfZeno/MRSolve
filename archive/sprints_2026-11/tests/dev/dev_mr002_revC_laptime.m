% dev_mr002_revC_laptime (2 Nov 2026): event times of the ORIGINAL MR002 hardpoints vs the rev C (tabbed) rear,
% front frozen (identical). Same car in every other respect, so any delta is the rear geometry alone.
% Also lists every scalar car.derived field that moved, to show the mechanism. Read-only; writes tests/results/mr002_revC_laptime.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
B = load(fullfile(root, 'reports', 'MR002_tab', 'MR002_tab_rear.mat'));
names = {'MR002 original', 'MR002 rev C (tabbed rear)'};
cars = cell(1, 2);
cars{1} = carMR002();
c1 = carMR002(); c1.chassis.rearPostX_mm = 1720; c1.geometry.hpRear = B.hpRear;
c1.geometry.wheelbaseBallJoint_mm = c1.geometry.hpRear.lower.ballJoint0(1) - c1.geometry.hpFront.lower.ballJoint0(1);
cars{2} = c1;
fprintf('wheelbase (ball joint) original %.2f -> rev C %.2f mm; front hardpoints identical: %d\n', ...
    cars{1}.geometry.wheelbaseBallJoint_mm, c1.geometry.wheelbaseBallJoint_mm, isequaln(cars{1}.geometry.hpFront, c1.geometry.hpFront));
R = cell(1, 2); D = cell(1, 2);
for k = 1:2
    t0 = tic;
    car = carDerive(cars{k}, 'full'); D{k} = car.derived;
    R{k} = runAllEvents(car, struct(), struct('progress', @(f, m) []));
    fprintf('%s done in %.0f s\n', names{k}, toc(t0)); disp(R{k}.summary);
end
S = [R{1}.summary; R{2}.summary]; S.Properties.RowNames = names; disp(S);
d = R{2}.summary{1, :} - R{1}.summary{1, :};
fprintf('\nDELTA rev C - original:\n'); 
vn = R{1}.summary.Properties.VariableNames;
for i = 1:numel(vn), fprintf('  %-18s %+10.4f   (%+.3f %%)\n', vn{i}, d(i), 100 * d(i) / R{1}.summary{1, i}); end
fprintf('\nscalar car.derived fields that changed:\n');
f = fieldnames(D{1});
for i = 1:numel(f)
    a = D{1}.(f{i}); b = D{2}.(f{i});
    if isnumeric(a) && isnumeric(b) && isequal(size(a), size(b)) && numel(a) <= 4 && any(abs(a(:) - b(:)) > 1e-9 * max(1, abs(a(:))))
        fprintf('  %-28s %s -> %s\n', f{i}, mat2str(a, 5), mat2str(b, 5));
    end
end
save(fullfile(root, 'tests', 'results', 'mr002_revC_laptime.mat'), 'R', 'D', 'names');
fprintf('ALL DONE\n');
