% dev_mr001_design (25 Oct 2026): the MR001 geometry for the chassis CAD deadline.
%   A. dimensions stage (wheelbase / track on robust points + slalom check) -> ledger candidates
%   B. ranked corner optimizer, front and rear, from the generic seed
%   C. setup (springs / bars / camber / bias) constrained to K in [0.5 1.5] deg/g
%   D. exports: MR001_geometry.mat (carMR001 loads it), hardpoint xlsx (Both Sides = chassis nodes),
%      drawings, setup sheet, rules, steering, events
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR001'); if ~isfolder(out), mkdir(out); end
tAll = tic;

%% A. dimensions --------------------------------------------------------------
car = carMR001();
fprintf('A. dimensions stage on %s (seed geometry)\n', car.meta.hardpointSet);
[carD, RD] = optimizeEverything(car, struct('stages', {{'dimensions'}}, 'robust', struct('n', 3, 'seed', 2026), ...
    'stability', 'off', 'wheelbaseGrid', [1.525 1.55 1.60 1.65], 'trackFrontGrid', [1.15 1.20 1.25], 'slalom', true));
SD = RD.detail.dimensions; disp(SD.grid); fprintf('%s\n', SD.lines{1});
save(fullfile(out, 'MR001_dimensions.mat'), 'SD', 'RD');
b = SD.best;
mr001Confirm('geometry.wheelbase_m', b.wheelbase_m, 'stageDimensions 25 Oct 2026 (robust points + slalom check)', sprintf('%s', SD.note), 'candidate');
mr001Confirm('geometry.trackFront_m', b.trackFront_m, 'stageDimensions 25 Oct 2026', '', 'candidate');
mr001Confirm('geometry.trackRear_m', b.trackRear_m, 'stageDimensions 25 Oct 2026', '', 'candidate');
fprintf('A done in %.0f s\n', toc(tAll));

%% B. ranked corners ---------------------------------------------------------
car = carMR001();                                  % re-seeded at the chosen dimensions
res = struct();
for c = {'front', 'rear'}
    t0 = tic;
    [carC, r] = optimizeCorner(car, c{1}, struct('method', 'ranked', 'seed', 'generic', 'nStarts', 12, 'rng', 0));
    fprintf('\n==== %s: feasible=%d gMax=%.3g cost=%.4g time %.0fs\n', c{1}, r.ranked.feasible, r.ranked.gMax, r.cost, toc(t0));
    st = r.ranked.cornerStages;
    for k = 1:numel(st), fprintf('  %-12s value %10.4g target %-14s err %8.4g tol %g %s\n', st(k).metric, st(k).value, mat2str(st(k).target, 4), st(k).error, st(k).tol, ternary(abs(st(k).error) <= st(k).tol, 'MET', 'miss')); end
    res.(c{1}) = r; car = carC;
    hpFront = car.geometry.hpFront; hpRear = car.geometry.hpRear; label = sprintf('MR001 ranked design %s (%s corner done)', datestr(now, 'yyyy-mm-dd HH:MM'), c{1});
    save(fullfile(out, 'MR001_geometry.mat'), 'hpFront', 'hpRear', 'label', 'res');
end
car = carDerive(car, 'standard', true);
rules = checkRules(car); fprintf('\nrules allPass=%d nFailed=%d\n', rules.allPass, rules.nFailed); disp(rules.table);
S = steeringSystem(car); fprintf('%s\n', S.lines{:});
fprintf('B done in %.0f s\n', toc(tAll));

%% C. setup ---------------------------------------------------------------
car = carMR001();                                  % the designed geometry from MR001_geometry.mat
t0 = tic;
[carS, RS] = optimizeSetup(car, struct('stability', 'constrain', 'Kband', [0.5 1.5], 'seed', 1));
fprintf('\nsetup: J %.2f -> %.2f accepted=%d (%.0f s)\n', RS.J0, RS.J, RS.accepted, toc(t0));
if isfield(RS, 'stability') && ~isempty(RS.stability), disp(RS.stability); end
if RS.accepted
    car = carS;
    for p = {'setup.springRateFront_Npmm', 'setup.springRateRear_Npmm', 'setup.arbFront_NmPerDeg', 'setup.arbRear_NmPerDeg', 'setup.staticCamberFront_deg', 'setup.staticCamberRear_deg', 'setup.brakeBiasFront'}
        try, mr001Confirm(p{1}, getNested(car, p{1}), 'optimizeSetup 25 Oct 2026 (K in [0.5 1.5] deg/g)', '', 'candidate'); catch ME, fprintf('ledger %s: %s\n', p{1}, ME.message); end
    end
end
save(fullfile(out, 'MR001_setup.mat'), 'RS');

%% D. exports ---------------------------------------------------------------
car = carMR001(); car = carDerive(car, 'standard', true);
a = runAllEvents(car); disp(a.summary);
hardpointsToXlsx(car, fullfile(out, 'MR001_Suspension_Hardpoints.xlsx'));
exportDrawings(car, out);
try, setupSheet(car, fullfile(out, 'MR001_setup_sheet.xlsx')); catch ME, fprintf('setupSheet: %s\n', ME.message); end
mr001Status('xlsx');
save(fullfile(out, 'MR001_design.mat'), 'car', 'res', 'rules', 'S', 'a', 'RS', 'SD');
fprintf('ALL DONE in %.0f s\n', toc(tAll));
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end
