% step3_scoreBuildCar: MRSolve Step 3 score check - the flat spec must score what the old chain scored.
%   runInBackground('tests/dev/step3_scoreBuildCar.m')       (~7-8 min: one legacy score)
% Prints one STEP3 SCORE line to tests/results/step3_scoreBuildCar.log and saves tests/results/step3_score.mat.
% Pass = uncapped total 368.2661 (to 1e-4; bit-for-bit against tests/baseline/MR002F_score.mat when present) and
% bars exactly [700 500] N m/deg.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
wState = warning('off', 'all');   % restored at the end (15 Nov 2026: a following run_all_tests in the same session lost its verifyWarning checks)
t0 = tic;
car = buildCar('MR002F');
ctx = buildScoringContext(struct('TminSource', 'legacy-FSG26-scaled'));
S = fsScoreCar(car, ctx, 'legacy');
P = S.pointsUncapped.total;
ok = abs(P - 368.2661) < 1e-4 && isequal(S.bars, [700 500]);
bf = NaN;
bfile = fullfile(root, 'tests', 'baseline', 'MR002F_score.mat');
if isfile(bfile)
    E = load(bfile);
    bf = isequal(P, E.points) && isequal(S.pointsUncapped.perEvent, E.perEvent) && isequal(S.times, E.T) && isequal(S.bars, E.A);
end
fprintf('STEP3 SCORE %.6f FS pts (target 368.2661, diff %.3g), bars %s, per event %s, specHash %s, bit-for-bit vs baseline %d, PASS %d, %.0f s\n', ...
    P, P - 368.2661, mat2str(S.bars), mat2str(S.pointsUncapped.perEvent, 8), car.meta.specHash(1:12), bf, ok, toc(t0));
save(fullfile(root, 'tests', 'results', 'step3_score.mat'), 'S', 'ok', 'bf');
warning(wState);
