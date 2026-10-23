% dev_setup_fresh (24 Oct 2026): springs / bars / bias / camber on the fresh
% geometry (reports/design_2026-10-24/ranked_fresh.mat), with the trail-brake
% stability constraint, then a tyre-robustness check of old vs new setup.
warning('off', 'all');
out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24');
S0 = load(fullfile(out, 'ranked_fresh.mat'), 'car');
car = S0.car;
t0 = tic;
[car2, r] = optimizeSetup(car, struct('stability', 'constrain', 'maxEvals', 120, 'bench', benchFromCar(car)));
fprintf('optimizeSetup %.0fs accepted=%d J %.3f -> %.3f\n', toc(t0), r.accepted, r.J0, r.J);
for k = 1:numel(r.vars), fprintf('  %-32s %10.3f -> %10.3f\n', r.vars{k}, r.x0(k), r.x(k)); end
disp(r.stability0); disp(r.stability);
d = carDerive(car2).derived; fprintf('ride freq F %.2f R %.2f Hz; LLTD front %.3f; roll grad %.2f deg/g\n', d.rideFreqFront_Hz, d.rideFreqRear_Hz, d.LLTD_front, d.rollGradient_degPerG);
R = tyreRobustness({'fresh geometry, old setup', car; 'fresh geometry, optimized setup', car2}, struct('nLHS', 6));
disp(R.summary); fprintf('win rate: %s\n', mat2str(R.winRate, 3));
car = car2; save(fullfile(out, 'setup_fresh.mat'), 'car', 'r', 'R');
setupSheet(car, fullfile(out, 'setup_sheet_2026-10-24.xlsx'));
disp('DONE');
