function tests = test_fsScoreCar
%TEST_FSSCORECAR MRSolve Step 1: the one FS 2027 scorer (scoring/fsScoreCar.m) and its sealed context.
% Long (~12-15 min: one legacy score ~410 s + one qss score): run it with
%   runTestsInBackground({'test_fsScoreCar'}, 'step1_fsScoreCar')
% The legacy score is computed ONCE in setupOnce (from an empty temporary folder, with a snapshot of the repository
% before and after) and shared by the tests below.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
tc.TestData.root = root;
tc.TestData.expected = load(fullfile(root, 'tests', 'baseline', 'MR002F_score.mat'));
[car, spr, kw] = baselineCar(root);
tc.TestData.car = car; tc.TestData.spr = spr; tc.TestData.kw = kw;
tc.TestData.ctx = buildScoringContext(struct('TminSource', 'legacy-FSG26-scaled'));
work = tempname; mkdir(work); tc.TestData.work = work;
here = pwd; back = onCleanup(@() cd(here));
before = repoSnapshot(root);
cd(work);
S = fsScoreCar(car, tc.TestData.ctx, 'legacy');
cd(here);
after = repoSnapshot(root);
tc.TestData.S = S;
d = dir(work); tc.TestData.workListing = setdiff({d.name}, {'.', '..'});
tc.TestData.repoChanges = setxor(before, after);
E = tc.TestData.expected;
fprintf('STEP1 legacy: %.6f pts (baseline %.6f, diff %.3g), per event %s (diff %s), bars %s, branch %s, %.0f s\n', ...
    S.pointsUncapped.total, E.points, S.pointsUncapped.total - E.points, mat2str(S.pointsUncapped.perEvent, 8), ...
    mat2str(S.pointsUncapped.perEvent - E.perEvent, 3), mat2str(S.bars), S.legacy.used, S.timing.total_s);
fprintf('STEP1 legacy times %s (diff %s); bit-for-bit points/times/bars: %d/%d/%d\n', mat2str(S.times, 10), ...
    mat2str(S.times - E.T, 3), isequal(S.pointsUncapped.total, E.points) && isequal(S.pointsUncapped.perEvent, E.perEvent), ...
    isequal(S.times, E.T), isequal(S.bars, E.A));
end

function teardownOnce(tc)
if isfield(tc.TestData, 'work') && isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

% ---------------------------------------------------------------------------------------------------------- tests
function testLegacyReproducesBaseline(tc)
S = tc.TestData.S; E = tc.TestData.expected;
tc.verifyEqual(tc.TestData.spr.springLbIn, E.spr.springLbIn, 'car build: springs differ from the baseline''s');
tc.verifyEqual(tc.TestData.kw, E.wheelRateTarget, 'RelTol', 1e-12, 'car build: wheel-rate target differs from the baseline''s');
tc.verifyEqual(S.pointsUncapped.total, E.points, 'AbsTol', 0.01, 'total FS points');
tc.verifyEqual(S.pointsUncapped.perEvent, E.perEvent, 'AbsTol', 0.01, 'per-event FS points');
tc.verifyEqual(S.bars, E.A, 'anti-roll bars (exact)');
tc.verifyEqual(S.pointsUncapped.total, 368.27, 'AbsTol', 0.006, 'reference 368.27 (score log)');
tc.verifyEqual(S.fidelity, 'legacy');
tc.verifyTrue(any(strcmp(S.legacy.used, {'coarse', 'fine'})));
end

function testCappedNotAboveUncapped(tc)
S = tc.TestData.S;
tc.verifyLessThanOrEqual(S.pointsCapped.perEvent, S.pointsUncapped.perEvent);
tc.verifyLessThanOrEqual(S.pointsCapped.total, S.pointsUncapped.total);
tc.verifyLessThanOrEqual(S.pointsCapped.perEvent, [50 50 100 250]);
tc.verifyEqual(S.pointsUncapped.perEvent(2), 53.13, 'AbsTol', 0.005, 'uncapped skidpad');
tc.verifyEqual(S.pointsCapped.perEvent(2), 50, 'capped skidpad = Pmax');
tc.verifyEqual(S.pointsCapped.total, sum(S.pointsCapped.perEvent), 'AbsTol', 1e-12);
% default context carries no EFmin: Efficiency is NaN with a note, and never fills in as 75
tc.verifyTrue(isnan(S.pointsCapped.efficiency) && isnan(S.pointsUncapped.efficiency));
tc.verifyNotEmpty(S.pointsCapped.efficiencyNote);
tc.verifyTrue(isnan(S.pointsCapped.totalWithEfficiency));
end

function testNoFilesystemSideEffects(tc)
tc.verifyEmpty(tc.TestData.workListing, 'fsScoreCar wrote into the current folder');
tc.verifyEmpty(tc.TestData.repoChanges, 'fsScoreCar changed repository files (car/cache and tests/results excluded)');
% static check: no file / environment / persistent access in the scorer's own code
root = tc.TestData.root;
for f = {fullfile(root, 'scoring', 'fsScoreCar.m'), fullfile(root, 'scoring', 'private', 'fsEventTimesQSS.m'), ...
        fullfile(root, 'scoring', 'private', 'fsDynamicPoints.m'), fullfile(root, 'scoring', 'scoringContextHash.m'), ...
        fullfile(root, 'util', 'contentHash.m')}
    code = regexprep(fileread(f{1}), '%[^\n]*', '');
    hit = regexp(code, '\<(load|save|fopen|fileread|readtable|readmatrix|getenv|persistent|global|cd|dir|exist|isfile|evalin|assignin)\>', 'match');
    tc.verifyEmpty(hit, sprintf('%s uses %s', f{1}, strjoin(unique(hit), ', ')));
end
end

function testCtxHashStable(tc)
ctx = tc.TestData.ctx;
ctx2 = buildScoringContext(struct('TminSource', 'legacy-FSG26-scaled'));
tc.verifyEqual(ctx2.hash, ctx.hash, 'two builds from the same files');
tc.verifyEqual(scoringContextHash(ctx), ctx.hash);
tc.verifyEqual(tc.TestData.S.ctxHash, ctx.hash, 'fsScoreCar records ctx.hash');
tc.verifyTrue(tc.TestData.S.ctxVerified);
tc.verifyEqual(numel(tc.TestData.S.carHash), 16);
bad = ctx; bad.Tmin(1) = bad.Tmin(1) + 1e-3;
tc.verifyNotEqual(scoringContextHash(bad), ctx.hash, 'a changed Tmin changes the hash');
tc.verifyError(@() fsScoreCar(tc.TestData.car, bad, 'legacy'), 'fsScoreCar:ctxHash');
bad = ctx; bad.tracks.autocross{1}.length = bad.tracks.autocross{1}.length + 1;
tc.verifyNotEqual(scoringContextHash(bad), ctx.hash, 'a changed course changes the hash');
p = ctx; p.provenance.builtAt = 'another day';
tc.verifyEqual(scoringContextHash(p), ctx.hash, 'provenance is not hashed');
end

function testBarsBoundActive(tc)
S = tc.TestData.S;
tc.verifyEqual(S.barsBoundActive, [true true]);
tc.verifyTrue(S.boundActive);
tc.verifyEqual(S.bars, S.barBox(:, 2)', 'baseline bars at the box maxima');
tc.verifyNotEmpty(S.warnings(contains(S.warnings, 'bound-active')));
end

function testScoresUseFsScore2027Rules(tc)
S = tc.TestData.S; ctx = tc.TestData.ctx;
[P, per] = fsScore2027(S.times, ctx.Tmin);
tc.verifyEqual(S.pointsUncapped.total, P, 'ctx.rules reproduce rules/fsScore2027 exactly');
tc.verifyEqual(S.pointsUncapped.perEvent, per);
[Ps, pers] = fsScore2027(S.times, ctx.stretch.Tmin);
tc.verifyEqual(S.stretch.pointsUncapped.total, Ps);
tc.verifyEqual(S.stretch.pointsUncapped.perEvent, pers);
tc.verifyEqual(ctx.stretch.Tmin, ctx.Tmin, 'legacy context: stretch Tmin = scoring Tmin');
tc.verifyEqual(ctx.Tmin(1:2), [3.369 4.678]);
end

function testQssIsOneDeterministicSolve(tc)
car = tc.TestData.car; ctx = tc.TestData.ctx; L = tc.TestData.S.legacy;
Q = fsScoreCar(car, ctx, 'qss');
fprintf('STEP1 qss: %.6f pts, per event %s, bars %s, %.0f s (legacy coarse %.6f, fine %.6f)\n', Q.pointsUncapped.total, ...
    mat2str(Q.pointsUncapped.perEvent, 8), mat2str(Q.bars), Q.timing.total_s, L.coarse.P, L.fine.P);
tc.verifyFalse(isfield(Q, 'legacy'), 'qss has no max-of-two');
tc.verifyTrue(all(isfinite([Q.times, Q.pointsUncapped.perEvent, Q.bars])));
tc.verifyFalse(Q.barSearch.coarse);
tc.verifyEqual(Q.barSearch.V_mps, unique(ctx.Vc([1 end])));
if ~getfield_or(car.sim, 'mmdGrid', false)
    % trim-solve MMM: the coarse flag is inert, so qss == the legacy coarse branch bit for bit
    tc.verifyEqual(Q.pointsUncapped.total, L.coarse.P);
    tc.verifyEqual(Q.bars, L.coarse.bars);
    tc.verifyEqual(Q.times, L.coarse.T);
end
end

function testFidelityAndOptionErrors(tc)
car = tc.TestData.car; ctx = tc.TestData.ctx;
tc.verifyError(@() fsScoreCar(car, ctx, '7dof'), 'fsScoreCar:notImplemented');
tc.verifyError(@() fsScoreCar(car, ctx, 'qss-fine'), 'fsScoreCar:notImplemented');
tc.verifyError(@() fsScoreCar(car, ctx, 'bogus'), 'fsScoreCar:fidelity');
tc.verifyError(@() fsScoreCar(car, ctx), 'fsScoreCar:args');
tc.verifyError(@() fsScoreCar(car, ctx, 'qss', struct('nope', 1)), 'fsScoreCar:opts');
tc.verifyError(@() fsScoreCar(car, rmfield(ctx, 'Tmin'), 'qss'), 'fsScoreCar:ctx');
tc.verifyError(@() buildScoringContext(struct('TminSource', 'FSG26')), 'buildScoringContext:TminSource');
end

function testDefaultCvContextNeedsFsaaLayout(tc)
% FS2027_ctx_v1 default = FSAA26 CV Tmin; AX / Endurance need the FSAA 2026 layouts (course correction)
csv = fullfile(tc.TestData.root, 'data', 'scoring', 'FSAA26_CV_Tmin.csv');
if isfile(csv)
    tc.verifyError(@() buildScoringContext(), 'fsaaCourseCorrection:noLayout');
else
    tc.verifyError(@() buildScoringContext(), 'buildScoringContext:csv');
end
tc.verifyError(@() fsaaCourseCorrection([49.515 1346.517], {'lap', 'total'}, tc.TestData.ctx.tracks, [], tc.TestData.car), ...
    'fsaaCourseCorrection:noLayout');
end

function testCourseCorrectionArithmetic(tc)
% FSAA "layout" = the first ensemble course and an ensemble of that one course: ratio 1 (per lap), 1/2 (total of 2 laps)
tr = tc.TestData.ctx.tracks; car = buildScoringCar(tc.TestData.car);
one = struct('autocross', {tr.autocross(1)}, 'endurance', {tr.endurance(1)});
lay = struct('autocross', tr.autocross{1}, 'endurance', tr.endurance{1}, 'enduranceLaps', 2);
[T1, i1] = fsaaCourseCorrection([50 1000], {'lap', 'lap'}, one, lay, car);
tc.verifyEqual(T1, [50 1000], 'AbsTol', 1e-9);
tc.verifyEqual(i1.ratio, [1 1], 'AbsTol', 1e-12);
T2 = fsaaCourseCorrection([50 1000], {'lap', 'total'}, one, lay, car);
tc.verifyEqual(T2, [50 500], 'AbsTol', 1e-9);
tc.verifyError(@() fsaaCourseCorrection([50 1000], {'lap', 'total'}, one, rmfield(lay, 'enduranceLaps'), car), 'fsaaCourseCorrection:laps');
end

function testSaveScoringContext(tc)
ctx = tc.TestData.ctx; d = tempname;
[m, j] = saveScoringContext(ctx, d);
L = load(m, 'ctx');
tc.verifyEqual(L.ctx.hash, ctx.hash);
tc.verifyEqual(scoringContextHash(L.ctx), ctx.hash, 'the saved context still matches its seal');
J = jsondecode(fileread(j));
tc.verifyEqual(J.hash, ctx.hash);
tc.verifyEqual(J.TminSource, 'legacy-FSG26-scaled');
tc.verifyFalse(isfield(J, 'tracks'));
[~, nm] = fileparts(m); tc.verifyEqual(nm, 'FS2027_ctx_v1_legacyFSG26');
bad = ctx; bad.Vc = bad.Vc + 1;
tc.verifyError(@() saveScoringContext(bad, d), 'saveScoringContext:hash');
rmdir(d, 's');
end

% ---------------------------------------------------------------------------------------------------------- helpers
function [car, spr, kw] = baselineCar(root)
% the car of tests/baseline/makeBaseline.m lines 21-27 ('score' part), call for call
rep = fullfile(root, 'reports', 'MR002F');
car0 = applyFundamentals(mr005fAero(carMR002Eref()));
F = load(fullfile(rep, 'solve_front_car_r77_act75v3.mat'), 'hp'); R = load(fullfile(rep, 'solve_rear_car_r78_act65v3.mat'), 'hp');
c0d = car0; if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
kw = [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm];
[car, spr] = matchSprings(mr005fSetFront(car0, F.hp, R.hp), kw);
end

function c = buildScoringCar(car)
c = aeroConfig(car, 'full'); if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end

function s = repoSnapshot(root)
% path | modified | bytes of every repository file except the documented caches / logs
d = dir(fullfile(root, '**', '*')); d = d(~[d.isdir]);
skip = {fullfile(root, 'car', 'cache'), fullfile(root, 'tests', 'results'), fullfile(root, '.git')};
keep = true(size(d));
for k = 1:numel(skip), keep = keep & ~startsWith({d.folder}', skip{k}); end
d = d(keep);
s = arrayfun(@(x) sprintf('%s|%.10f|%d', fullfile(x.folder, x.name), x.datenum, x.bytes), d, 'UniformOutput', false);
end
