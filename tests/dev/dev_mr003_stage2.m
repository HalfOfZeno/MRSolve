% dev_mr003_stage2 (2 Nov 2026): MR003 STEP 2 - one ranked corner solve on the MR003 stations.
% env MR003_AXLE = front | rear, MR003_SEED = generic | car, MR003_NSTARTS (default 16), MR003_TAG (default seed)
% Writes reports/MR003/solve_<axle>_<tag>.mat. Run with job_mr003_s2_<axle>_<seed>.bat (4 in parallel).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR003');
axle = getenv('MR003_AXLE'); seed = getenv('MR003_SEED');
ns = str2double(getenv('MR003_NSTARTS')); if isnan(ns), ns = 16; end
tag = getenv('MR003_TAG'); if isempty(tag), tag = seed; end
lay = getenv('MR003_LAYOUT'); if isempty(lay), lay = 'MR003_layout.mat'; end
car = carMR003(struct('geometry', false, 'layout', lay));
fprintf('layout file %s\n', lay);
fprintf('MR003 %s solve, seed %s, nStarts %d, %s\n', axle, seed, ns, datestr(now));
bx = car.chassis.(ternary(strcmp(axle, 'front'), 'cornerBoxFront_mm', 'cornerBoxRear_mm')); disp(bx);
rp = rankedParams(car, axle);
hp0 = car.geometry.(ternary(strcmp(axle, 'front'), 'hpFront', 'hpRear'));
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
save(fullfile(out, sprintf('solve_%s_%s.mat', axle, tag)), 'hp', 'RR', 'd0', 'd1', 'g1', 'axle', 'seed', 'ns');
fprintf('S2 DONE %s\n', datestr(now));
function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end
