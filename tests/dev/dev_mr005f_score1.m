warning('off','all'); out = fullfile(pwd, 'reports', 'MR005F'); lay = mr005fLayout();
F = load(fullfile(out, 'solve_front_generic_rctrail.mat')); R = load(fullfile(out, 'solve_rear_car.mat'));
c = mr005fSetFront(carMR005(struct('layoutPath', lay)), F.hp, R.hp); t0 = tic; p = mr005fScore(c);
fprintf('RCTRAIL + rear car: %.2f FS points (%.0f s) %s\n', p, toc(t0), datestr(now));