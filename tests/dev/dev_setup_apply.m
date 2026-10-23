% dev_setup_apply (24 Oct 2026): apply the optimizeSetup result printed in
% tests/results/setup_fresh.log (the run crashed afterwards on a stale tyre
% box), then the old-vs-new tyre-robustness comparison and the setup sheet.
warning('off', 'all');
out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24');
S0 = load(fullfile(out, 'ranked_fresh.mat'), 'car');
car = S0.car; car.tires.unc = tire_params_prior().unc;
car2 = car;
car2.setup.springRateFront_Npmm = 39.404; car2.setup.springRateRear_Npmm = 26.269;
car2.setup.arbFront_NmPerDeg = 400; car2.setup.arbRear_NmPerDeg = 0;
car2.setup.brakeBiasFront = 0.586; car2.setup.staticCamberFront_deg = -3.195; car2.setup.staticCamberRear_deg = -0.937;
car2 = carRederiveTotals(car2); if isfield(car2, 'derived'), car2 = rmfield(car2, 'derived'); end
car2 = carDerive(car2);
d = car2.derived; fprintf('ride freq F %.2f R %.2f Hz; LLTD front %.3f; roll grad %.2f deg/g\n', d.rideFreqFront_Hz, d.rideFreqRear_Hz, d.LLTD_front, d.rollGradient_degPerG);
R = tyreRobustness({'fresh geometry, old setup', car; 'fresh geometry, optimized setup', car2}, struct('nLHS', 6));
disp(R.summary); fprintf('win rate: %s\n', mat2str(R.winRate, 3)); disp(R.tornado);
rules = checkRules(car2); fprintf('rules allPass=%d\n', rules.allPass);
car = car2; save(fullfile(out, 'setup_fresh.mat'), 'car', 'R', 'rules');
setupSheet(car, fullfile(out, 'setup_sheet_2026-10-24.xlsx'));
disp('DONE');
