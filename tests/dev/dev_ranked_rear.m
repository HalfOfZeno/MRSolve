% dev_ranked_rear (24 Oct 2026): re-design the REAR corner only with the
% bump-steer-first rear order, starting from the front of ranked_fresh.mat.
warning('off', 'all');
out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24');
S0 = load(fullfile(out, 'ranked_fresh.mat'), 'car', 'res');
car = S0.car; car.design.rearBumpSteerFirst = true; res = S0.res;
t0 = tic;
[car, r] = optimizeCorner(car, 'rear', struct('method', 'ranked', 'seed', 'generic', 'nStarts', 12, 'rng', 0));
fprintf('\n==== rear (bump steer first): feasible=%d gMax=%.3g cost=%.4g time %.0fs\n', r.ranked.feasible, r.ranked.gMax, r.cost, toc(t0));
st = r.ranked.cornerStages;
for k = 1:numel(st), fprintf('  %-12s value %10.4g target %-14s err %8.4g tol %g %s\n', st(k).metric, st(k).value, mat2str(st(k).target, 4), st(k).error, st(k).tol, ternary(abs(st(k).error) <= st(k).tol, 'MET', 'miss')); end
res.rear = r;
car = carDerive(car, 'standard', true);
rules = checkRules(car); fprintf('\nrules allPass=%d nFailed=%d\n', rules.allPass, rules.nFailed); disp(rules.table);
S = steeringSystem(car); fprintf('%s\n', S.lines{:});
a = runAllEvents(car); disp(a.summary);
d = car.derived; fprintf('rollSteer front %.4g rear %.4g deg/deg; rollCamber front %.3f rear %.3f; rc heights %.1f / %.1f mm\n', d.rollSteerFront_degPerDeg, d.rollSteerRear_degPerDeg, d.rollCamberCoeffFront, d.rollCamberCoeffRear, 1000*d.rcHeightFront_m, 1000*d.rcHeightRear_m);
hardpointsToXlsx(car, fullfile(out, 'Suspension_Hardpoints_2026-10-24.xlsx'));
exportDrawings(car, out);
save(fullfile(out, 'ranked_fresh.mat'), 'car', 'res', 'rules', 'S', 'a');
disp('DONE');
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end
