% dev_mr002_revD_cliff (2 Nov 2026): how much lap time does REAR toe compliance cost? Geometry = rev D variant b (env MR002_TAG, default b);
% after carDerive the derived rear complianceRear.toePerFy is overwritten with a ladder of values (deg/N, negative = toe-in under load).
% Original MR002 = -0.00092, b = -0.00454, first rev D solve = ~ -0.03. Read-only; writes tests/results/mr002_revD_cliff_<tag>.mat
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
if exist('setup', 'file') ~= 2, run(fullfile(root, 'setup.m')); end
tag = getenv('MR002_TAG'); if isempty(tag), tag = 'b'; end
B = load(fullfile(root, 'reports', 'MR002_revD', ['MR002_revD_rear_' tag '.mat']));
c1 = carMR002(); c1.chassis.rearPostX_mm = 1720; c1.geometry.hpRear = B.hpRear;
c1.geometry.wheelbaseBallJoint_mm = c1.geometry.hpRear.lower.ballJoint0(1) - c1.geometry.hpFront.lower.ballJoint0(1);
car0 = carDerive(c1, 'full');
% overriding car.derived.complianceRear after carDerive has NO effect (the events re-derive), so the ladder is built from the structure model instead:
% model 'rigid' (no compliance) and pickupStiffness_Npmm (the chassis tab, the softest item) from stiff to soft, re-derived each time.
kt = [inf 60000 15000 6000 3000 1500 750];   % inf = rigid
T = nan(numel(kt), 4); CF = nan(numel(kt), 1);
for i = 1:numel(kt)
    c = c1;
    if isinf(kt(i)), c.structure.compliance.model = 'rigid'; else, c.structure.compliance.model = 'derived'; c.structure.compliance.pickupStiffness_Npmm = kt(i); end
    c = carDerive(c, 'full'); CF(i) = c.derived.complianceRear.toePerFy;
    R = runAllEvents(c, struct(), struct('progress', @(f, m) []));
    T(i, :) = [R.accel.res.lap_time, R.skidpad.res.lap_time, R.autocross.res.lap_time, R.endurance.res.lap_time];
    fprintf('tab k %7g N/mm  rear toePerFy %+.5f  accel %.4f skidpad %.4f autocross %.3f endurance_lap %.3f\n', kt(i), CF(i), T(i, :));
end
lad = kt;
save(fullfile(root, 'tests', 'results', ['mr002_revD_cliff_' tag '.mat']), 'lad', 'T', 'CF');
fprintf('CLIFF DONE\n');
