% dev_mr001_setup4 (25 Oct 2026): run 4 = the SETUP stage alone on the final MR001 geometry
% (reports/MR001/MR001_geometry.mat = run 3 front + run 2 rear) after the two optimizeSetup fixes:
%   - ride-frequency band from car.design.rideFreqTarget_Hz (+/- 0.35 Hz): run 2 climbed to the
%     catalogue ceiling (113.8 N/mm front, ~5.7 Hz) because the quasi-static lap sim has no road input
%   - the loop's late-brake test at 0.7 x the seed's measured limit (run 2 was rejected 4.9 -> 1.5 m
%     after 7400 s because the loop only ever tested a fixed 1.5 m)
% Writes reports/MR001/run4/: MR001_setup.mat (RS), MR001_setup_sheet.xlsx/.md, events; the ledger
% candidates (setup.*) only if the re-check accepts.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR001', 'run4'); if ~isfolder(out), mkdir(out); end
setenv('MR001_LEDGER', fullfile(root, 'reports', 'MR001', 'ledger.json'));   % the real ledger + MR001_geometry.mat beside it
tAll = tic;
car = carMR001();
fprintf('run4 setup on MR001 %s: f0 %.2f / %.2f Hz, band %.2f-%.2f / %.2f-%.2f\n', datestr(now, 'yyyy-mm-dd HH:MM'), ...
    getfield_or(carDerive(car, 'standard').derived, 'rideFreqFront_Hz', NaN), getfield_or(carDerive(car, 'standard').derived, 'rideFreqRear_Hz', NaN), ...
    car.design.rideFreqTarget_Hz(1) - 0.35, car.design.rideFreqTarget_Hz(1) + 0.35, car.design.rideFreqTarget_Hz(2) - 0.35, car.design.rideFreqTarget_Hz(2) + 0.35);
t0 = tic;
[carS, RS] = optimizeSetup(car, struct('stability', 'constrain', 'Kband', [0.5 1.5], 'fBand', 'design', 'seed', 1, ...
    'progress', @(f, m) fprintf('[%3.0f%%] %s\n', 100 * f, m)));
fprintf('\nsetup: J %.2f -> %.2f accepted=%d (%.0f s)\n', RS.J0, RS.J, RS.accepted, toc(t0));
if isfield(RS, 'stabilityReasons'), disp(RS.stabilityReasons); end
disp('--- seed'); disp(RS.stability0); disp('--- optimized'); disp(RS.stability);
disp([RS.labels(:) num2cell(RS.x0(:)) num2cell(RS.x(:))]);
disp('times seed / optimized'); disp(RS.times0); disp(RS.times);
save(fullfile(out, 'MR001_setup.mat'), 'RS');
if RS.accepted
    car = carS;
    for p = {'setup.springRateFront_Npmm', 'setup.springRateRear_Npmm', 'setup.arbFront_NmPerDeg', 'setup.arbRear_NmPerDeg', 'setup.staticCamberFront_deg', 'setup.staticCamberRear_deg', 'setup.brakeBiasFront'}
        try, mr001Confirm(p{1}, getNested(car, p{1}), 'optimizeSetup run 4, 25 Oct 2026 (K in [0.5 1.5] deg/g, f in design band)', '', 'candidate'); catch ME, fprintf('ledger %s: %s\n', p{1}, ME.message); end
    end
    car = carMR001();
end
car = carDerive(car, 'standard', true);
a = runAllEvents(car); disp(a.summary);
try, setupSheet(car, fullfile(out, 'MR001_setup_sheet.xlsx')); catch ME, fprintf('setupSheet: %s\n', ME.message); end
d = car.derived; fprintf('ride freq %.2f / %.2f Hz, Kphi %.0f / %.0f N m/deg (%.1f %% front)\n', d.rideFreqFront_Hz, d.rideFreqRear_Hz, d.KphiFront_NmPerDeg, d.KphiRear_NmPerDeg, 100 * d.pctRollStiffnessFront);
save(fullfile(out, 'MR001_setup_result.mat'), 'car', 'a', 'RS');
fprintf('ALL DONE in %.0f s\n', toc(tAll));
