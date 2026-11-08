% dev_mr002_revD_laptime2 (parameterised by env MR002_TAG; reads reports/MR002_revD/MR002_revD_rear_<tag>.mat) - orig dev_mr002_revD_laptime (2 Nov 2026): event times of rev D (leaned main hoop, re-solved tabbed rear) vs the ORIGINAL MR002 and rev C.
% Original and rev C come from tests/results/mr002_revC_laptime.mat (already computed). Front frozen. Read-only; writes tests/results/mr002_revD_laptime.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
P = load(fullfile(root, 'tests', 'results', 'mr002_revC_laptime.mat'));   % R, D, names (orig, rev C)
tag = getenv('MR002_TAG'); if isempty(tag), tag = 'x'; end
B = load(fullfile(root, 'reports', 'MR002_revD', ['MR002_revD_rear_' tag '.mat']));
c1 = carMR002(); c1.chassis.rearPostX_mm = 1720; c1.geometry.hpRear = B.hpRear;
c1.geometry.wheelbaseBallJoint_mm = c1.geometry.hpRear.lower.ballJoint0(1) - c1.geometry.hpFront.lower.ballJoint0(1);
t0 = tic; car = carDerive(c1, 'full'); Dd = car.derived;
Rd = runAllEvents(car, struct(), struct('progress', @(f, m) []));
fprintf('rev D done in %.0f s\n', toc(t0)); disp(Rd.summary);
names = {'MR002 original', 'MR002 rev C', ['MR002 rev D ' tag]};
S = [P.R{1}.summary; P.R{2}.summary; Rd.summary]; S.Properties.RowNames = names; disp(S);
vn = Rd.summary.Properties.VariableNames;
for ref = 1:2
    d = Rd.summary{1, :} - P.R{ref}.summary{1, :};
    fprintf('\nDELTA rev D - %s:\n', names{ref});
    for i = 1:numel(vn), fprintf('  %-18s %+10.4f   (%+.3f %%)\n', vn{i}, d(i), 100 * d(i) / P.R{ref}.summary{1, i}); end
end
fprintf('\nscalar car.derived fields that changed (rev C -> rev D):\n');
f = fieldnames(P.D{2});
for i = 1:numel(f)
    a = P.D{2}.(f{i}); b = Dd.(f{i});
    if isnumeric(a) && isnumeric(b) && isequal(size(a), size(b)) && numel(a) <= 4 && any(abs(a(:) - b(:)) > 1e-9 * max(1, abs(a(:))))
        fprintf('  %-28s %s -> %s\n', f{i}, mat2str(a, 5), mat2str(b, 5));
    end
end
R = {P.R{1}, P.R{2}, Rd}; Dall = {P.D{1}, P.D{2}, Dd};
save(fullfile(root, 'tests', 'results', ['mr002_revD_laptime_' tag '.mat']), 'R', 'Dall', 'names');
fprintf('ALL DONE\n');
