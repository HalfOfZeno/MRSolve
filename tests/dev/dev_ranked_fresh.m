% dev_ranked_fresh (24 Oct 2026): design BOTH corners from the generic seed
% (no v6 coordinates) with the 1.2-turn rack and the lower-arm mounts freed
% for the bump-steer stage. Saves the car + results to reports/design_2026-10-24.
warning('off', 'all');
out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24'); if ~isfolder(out), mkdir(out); end
car = carDefault();
res = struct();
for c = {'front', 'rear'}
    t0 = tic;
    [carC, r] = optimizeCorner(car, c{1}, struct('method', 'ranked', 'seed', 'generic', 'nStarts', 12, 'rng', 0));
    fprintf('\n==== %s: feasible=%d gMax=%.3g cost=%.4g time %.0fs\n', c{1}, r.ranked.feasible, r.ranked.gMax, r.cost, toc(t0));
    st = r.ranked.cornerStages;
    for k = 1:numel(st), fprintf('  %-12s value %10.4g target %-14s err %8.4g tol %g %s\n', st(k).metric, st(k).value, mat2str(st(k).target, 4), st(k).error, st(k).tol, ternary(abs(st(k).error) <= st(k).tol, 'MET', 'miss')); end
    res.(c{1}) = r; car = carC;
    save(fullfile(out, 'ranked_fresh.mat'), 'car', 'res');
end
car = carDerive(car, 'standard', true);
rules = checkRules(car); fprintf('\nrules allPass=%d nFailed=%d\n', rules.allPass, rules.nFailed); disp(rules.table);
S = steeringSystem(car); fprintf('%s\n', S.lines{:});
a = runAllEvents(car); disp(a.summary);
hardpointsToXlsx(car, fullfile(out, 'Suspension_Hardpoints_2026-10-24.xlsx'));
exportDrawings(car, out);
save(fullfile(out, 'ranked_fresh.mat'), 'car', 'res', 'rules', 'S', 'a');
disp('DONE');
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end
