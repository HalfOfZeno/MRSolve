% dev_mr001 (25 Oct 2026): does the MR001 seed assemble and run every solver?
warning('off', 'all');
car = carMR001();
fprintf('%s | %s\n', car.meta.name, car.meta.hardpointSet);
fprintf('wheelbase %.3f track %.3f/%.3f  wc front %s rear %s\n', car.geometry.wheelbase_m, car.geometry.trackFront_m, car.geometry.trackRear_m, ...
    mat2str(car.geometry.hpFront.wheel.center0, 5), mat2str(car.geometry.hpRear.wheel.center0, 5));
disp(car.geometry.hpFront.upper); disp(car.geometry.hpFront.bellcrank);
t0 = tic; car = carDerive(car, 'standard', true); fprintf('carDerive %.1f s\n', toc(t0));
d = car.derived; f = fieldnames(d);
for k = 1:numel(f), v = d.(f{k}); if isnumeric(v) && numel(v) <= 4, fprintf('  %-28s %s\n', f{k}, mat2str(v, 4)); end, end
[cF, cR, src] = carCompliance(car); fprintf('compliance (%s): front toe/Fy %.4g camber/Fy %.4g | rear %.4g %.4g deg/kN\n', src, cF.toePerFy*1000, cF.camberPerFy*1000, cR.toePerFy*1000, cR.camberPerFy*1000);
rules = checkRules(car); fprintf('rules allPass=%d nFailed=%d\n', rules.allPass, rules.nFailed); if rules.nFailed > 0, disp(rules.table(~rules.table.pass, :)); end
S = steeringSystem(car); fprintf('%s\n', S.lines{:});
a = runAllEvents(car); disp(a.summary);
g = a.accel.res.gear; fprintf('accel upshifts %d; endurance upshifts %d\n', nnz(diff(g) > 0), nnz(diff(a.endurance.res.gear) > 0));
mr001Status;
mr001Status('xlsx');
disp('DONE');
