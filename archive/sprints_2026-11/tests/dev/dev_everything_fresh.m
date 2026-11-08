% dev_everything_fresh (25 Oct 2026): the whole-car optimizer on the fresh design -
% chassis stiffness target, aero, steering, brakes on 4 rule courses per event,
% deforming car. Geometry / setup / mass were already designed on 24 Oct.
warning('off', 'all');
out = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'reports', 'design_2026-10-24');
S = load(fullfile(out, 'setup_fresh.mat'), 'car'); car = S.car; D = carDefault();
car.structure.compliance = D.structure.compliance; car.steering.stiffness_NmPerDeg = D.steering.stiffness_NmPerDeg;
car.chassis.massPerStiffness_kgPerNmDeg = D.chassis.massPerStiffness_kgPerNmDeg; car.chassis.torsionalStiffness_NmPerDeg = inf;
car.sim.racingLine = D.sim.racingLine; car.driver = D.driver;
t0 = tic;
[car2, R] = optimizeEverything(car, struct('stages', {{'chassis', 'aero', 'steering', 'brakes'}}, 'robust', struct('n', 4, 'seed', 2026), ...
    'compliance', 'derived', 'tyreBox', true, 'aeroEvals', 50, 'stability', 'check'));
fprintf('optimizeEverything %.0f s\n', toc(t0));
fprintf('%s\n', R.report{:});
disp(R.stages);
if isfield(R.detail, 'chassis'), fprintf('%s\n', R.detail.chassis.lines{:}); end
if isfield(R.detail, 'aero') && isfield(R.detail.aero, 'lines'), fprintf('%s\n', R.detail.aero.lines{:}); end
if isfield(R, 'marginal'), disp(R.marginal); end
% marginal returns of the structure stiffnesses on the finished car (nominal courses)
Rt = marginalReturns(car2, 'structure.compliance.pickupStiffness_Npmm', [3000 60000], struct('n', 7));
fprintf('%s\n', Rt.lines{:});
Rs = marginalReturns(car2, 'steering.stiffness_NmPerDeg', [10 300], struct('n', 7));
fprintf('%s\n', Rs.lines{:});
save(fullfile(out, 'everything_fresh.mat'), 'car2', 'R', 'Rt', 'Rs');
disp('DONE');
