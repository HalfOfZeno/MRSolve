% dev_mr004_stage2 (4 Nov 2026): MR004 STEP 2 - one ranked corner solve on the MR003 v3 stations with the MR004 car
% (car/carMR004.m: front bump steer first + held, rear rocker under the rear upper rail, rear damper eye under the rear
% damper bridge, MM-5 tab window, built-up unsprung model).
% env MR004_AXLE = front | rear, MR004_SEED = generic | car, MR004_NSTARTS (default 12), MR004_TAG (default seed)
% Writes reports/MR004/solve_<axle>_<tag>.mat. Run with job_mr004_s2_<axle>_<seed>.bat (4 in parallel).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR004'); if ~isfolder(out), mkdir(out); end
axle = getenv('MR004_AXLE'); seed = getenv('MR004_SEED');
ns = str2double(getenv('MR004_NSTARTS')); if isnan(ns), ns = 12; end
tag = getenv('MR004_TAG'); if isempty(tag), tag = seed; end
vr = getenv('MR004_VARIANT'); car = carMR004(struct('variant', vr));
if ~isempty(vr), tag = [tag '_' vr]; end
fprintf('MR004 %s solve, seed %s (%s), variant ''%s'', nStarts %d, %s\n', axle, seed, car.meta.hardpointSet, vr, ns, datestr(now));
isF = strcmp(axle, 'front');
if isF, disp(car.chassis.cornerBoxFront_mm); else, disp(car.chassis.cornerBoxRear_mm); disp(car.chassis.actuationPointZRear_mm); end
T = rankedTargets(car); disp({T.(axle).corner.metric; T.(axle).corner.hold});
rp = rankedParams(car, axle);
if isF, hp0 = car.geometry.hpFront; else, hp0 = car.geometry.hpRear; end
c0 = hpToCorner(hp0, rp, axle); [d0, g0] = evaluateCornerR(c0, rp);
prog = @(m) fprintf('  [%s] %s\n', datestr(now, 'HH:MM:SS'), m);
t0 = tic;
[hp, RR] = optimizeCornerRanked(car, axle, struct('seed', seed, 'nStarts', ns, 'stages', 'both', 'rng', 11, 'progress', prog));
c1 = hpToCorner(hp, rp, axle); [d1, g1] = evaluateCornerR(c1, rp);
fprintf('%s done in %.0f s: feasible %d gMax %.3f\n', upper(axle), toc(t0), RR.feasible, RR.gMax);
disp(RR.cornerStages); if isfield(RR, 'actuationStages'), disp(RR.actuationStages); end
fn = fieldnames(d1);
for k = 1:numel(fn)
    if isnumeric(d1.(fn{k})) && isscalar(d1.(fn{k})), fprintf('%-16s seed %10.4f  solved %10.4f\n', fn{k}, d0.(fn{k}), d1.(fn{k})); end
end
if isfield(c1, 'rocker'), [da, ga] = evaluateActuationR(c1, rp); fprintf('actuation: MR %.3f prog %.3f, max g %.3f\n', da.motionRatio, da.progression, max(ga)); end
save(fullfile(out, sprintf('solve_%s_%s.mat', axle, tag)), 'hp', 'RR', 'd0', 'd1', 'g1', 'axle', 'seed', 'ns', 'vr');
fprintf('S2 DONE %s\n', datestr(now));
