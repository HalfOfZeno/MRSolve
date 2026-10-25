% dev_mr001_design3 (25 Oct 2026): run 3 = run 2's rear + the FRONT re-designed inside the packaging boxes (rack X -120..80, rocker/damper Z <= 420, X -100..350): the MR001 geometry for the chassis CAD deadline.
%   A. dimensions stage (wheelbase / track on robust points + slalom check) -> ledger candidates
%   B. ranked corner optimizer, front and rear, from the generic seed
%   C. setup (springs / bars / camber / bias) constrained to K in [0.5 1.5] deg/g
%   D. exports: MR001_geometry.mat (carMR001 loads it), hardpoint xlsx (Both Sides = chassis nodes),
%      drawings, setup sheet, rules, steering, events
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR001', 'run3'); if ~isfolder(out), mkdir(out); end
setenv('MR001_LEDGER', fullfile(out, 'ledger.json'));     % run2 has its own ledger + geometry file (carMR001 looks beside the ledger)
tAll = tic;

%% A. dimensions: done in run 1 (1.525 / 1.25 / 1.209 by points, within 1 %); run2 uses the ledger decision 1.550 / 1.25 / 1.21
car = carMR001(); fprintf('run2 on %s: wheelbase %.3f tracks %.3f/%.3f, frame half-width %g / %g, hoops %g / %g\n', car.meta.hardpointSet, car.geometry.wheelbase_m, car.geometry.trackFront_m, car.geometry.trackRear_m, car.chassis.sideHalfWidth_mm, car.chassis.sideHalfWidthRear_mm, car.chassis.frontHoopX_mm, car.chassis.mainHoopX_mm);

%% B. ranked corners ---------------------------------------------------------
car = carMR001();                                  % re-seeded at the chosen dimensions
res = struct();
for c = {'front'}
    t0 = tic;
    [carC, r] = optimizeCorner(car, c{1}, struct('method', 'ranked', 'seed', 'generic', 'nStarts', 12, 'rng', 0));
    fprintf('\n==== %s: feasible=%d gMax=%.3g cost=%.4g time %.0fs\n', c{1}, r.ranked.feasible, r.ranked.gMax, r.cost, toc(t0));
    st = r.ranked.cornerStages;
    for k = 1:numel(st), fprintf('  %-12s value %10.4g target %-14s err %8.4g tol %g %s\n', st(k).metric, st(k).value, mat2str(st(k).target, 4), st(k).error, st(k).tol, ternary(abs(st(k).error) <= st(k).tol, 'MET', 'miss')); end
    res.(c{1}) = r; car = carC;
    hpFront = car.geometry.hpFront; hpRear = car.geometry.hpRear; label = sprintf('MR001 ranked design run3 %s (front in the packaging boxes; rear from run2)', datestr(now, 'yyyy-mm-dd HH:MM'));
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
chassisNodes(car, fullfile(out, 'MR001_chassis_nodes.xlsx')); chassisNodes(car, fullfile(out, 'MR001_chassis_nodes.csv'));
exportDrawings(car, out);
try, setupSheet(car, fullfile(out, 'MR001_setup_sheet.xlsx')); catch ME, fprintf('setupSheet: %s\n', ME.message); end
mr001Status('xlsx');
save(fullfile(out, 'MR001_design.mat'), 'car', 'res', 'rules', 'S', 'a', 'RS', 'SD');
fprintf('ALL DONE in %.0f s\n', toc(tAll));
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end
