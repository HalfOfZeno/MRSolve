function tests = test_fsScoringContextCV
%TEST_FSSCORINGCONTEXTCV MRSolve Step 1b: the default scoring context (FS Alpe Adria 2026 CV-class winners).
% Per-course Tmin by the reference-car speed transfer (scoring/fsTminTransfer.m) on real tier-A + generated courses,
% event-handbook Pmax (data/scoring/FSAA26_CV_Pmax.csv), FSG 2026 EV stretch benchmark.
% Long (~8-12 min: three context builds ~1-3 min each + one qss score ~4-5 min): run it with
%   runTestsInBackground({'test_fsScoringContextCV'}, 'step1b_cvContext')
% Pure-arithmetic tests (transfer, published FSAA scores, points at Tmin / Tmax) need no simulation.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
tc.TestData.root = root;
t = tic; ctx = buildScoringContext(); tb = toc(t);
tc.TestData.ctx = ctx; tc.TestData.buildTime_s = tb;
tc.TestData.cvCsv = readtable(fullfile(root, 'data', 'scoring', 'FSAA26_CV_Tmin.csv'), 'TextType', 'char', 'Delimiter', ',');
tc.TestData.pmCsv = readtable(fullfile(root, 'data', 'scoring', 'FSAA26_CV_Pmax.csv'), 'TextType', 'char', 'Delimiter', ',');
tc.TestData.stCsv = readtable(fullfile(root, 'data', 'scoring', 'FSG26_EV_Tmin.csv'), 'TextType', 'char', 'Delimiter', ',');
tc.TestData.index = readtable(fullfile(root, 'data', 'tracks', 'index.csv'), 'TextType', 'string', 'Delimiter', ',');
A = ctx.courses.autocross; E = ctx.courses.endurance;
fprintf('STEP1B ctx %s hash %s built in %.0f s; %d AX courses (%d real), %d END courses (%d real)\n', ctx.name, ctx.hash, tb, ...
    numel(A.slug), sum(strcmp(A.kind, 'real')), numel(E.slug), sum(strcmp(E.kind, 'real')));
fprintf('STEP1B vRefPool %.4f m/s, vAnchor FSAA %.6f m/s (pool check %.9f), FSG26 %.6f m/s, rAX %.4f, implied FSAA AX length %.1f m, ref same-layout AX/END %s\n', ...
    ctx.transfer.vRefPoolEND_mps, ctx.transfer.main.vAnchorEND_mps, ctx.transfer.main.vWinPoolEND_mps, ctx.transfer.stretch.vAnchorEND_mps, ...
    ctx.transfer.main.axSpeedRatio, ctx.transfer.diagnostics.impliedFsaaAxCourseLength_m, mat2str(ctx.transfer.diagnostics.refSameLayoutAxOverEnd, 4));
for ev = {'autocross', 'endurance'}
    C = ctx.courses.(ev{1}); T = ctx.courseTmin.(ev{1});
    for k = 1:numel(C.slug)
        fprintf('STEP1B %-9s %-28s %-9s w %.4f  L %7.1f m  vRef %6.3f  vWin %6.3f m/s  Tmin %7.3f s  (stretch %7.3f s)\n', ev{1}, C.slug{k}, ...
            C.kind{k}, C.weight(k), C.length_m(k), C.vRef_mps(k), C.vWin_mps(k), T(k), ctx.stretch.courseTmin.(ev{1})(k));
    end
end
end

% ---------------------------------------------------------------------------------------------------------- tests
function testCvContextBuilds(tc)
ctx = tc.TestData.ctx;
tc.verifyEqual(ctx.version, 'FS2027_ctx_v2');
tc.verifyEqual(ctx.name, 'FS2027_ctx_v2b', 'default: the car''s own CoP (L-S5-aeroCop)');
tc.verifyEqual(ctx.scoringCar.aeroCop, 'car');
tc.verifyEqual(ctx.TminSource, 'FSAA26-CV');
tc.verifyEqual(ctx.scoringMode, 'perCourse');
tc.verifyEqual(numel(ctx.hash), 16);
tc.verifyEqual(scoringContextHash(ctx), ctx.hash);
tc.verifyEqual(ctx.realWeight, 0.5, 'default realWeight');
% Acceleration / Skidpad Tmin straight from the CSV
C = tc.TestData.cvCsv; ev = lower(strtrim(C.event));
tc.verifyEqual(ctx.Tmin(1), C.tmin_s(ismember(ev, {'accel', 'acceleration'})), 'accel Tmin = CSV');
tc.verifyEqual(ctx.Tmin(2), C.tmin_s(ismember(ev, {'skid', 'skidpad'})), 'skidpad Tmin = CSV');
tc.verifyEqual(ctx.Tmin(1:2), [3.831 5.044], 'FSAA26 CV accel / skid winners');
tc.verifyTrue(all(isnan(ctx.Tmin(3:4))), 'AX / END Tmin are per course');
% real courses = tier-A rows of index.csv (use_as event or both), real first then the 6 generated
I = tc.TestData.index;
for ev = {'autocross', 'endurance'}
    want = I.slug(I.ensemble_tier == "A" & (I.use_as == ev{1} | I.use_as == "both"));
    K = ctx.courses.(ev{1});
    tc.verifyEqual(sort(K.slug(strcmp(K.kind, 'real'))), sort(cellstr(want))', sprintf('%s real pool = index.csv tier A', ev{1}));
    tc.verifyEqual(sum(strcmp(K.kind, 'generated')), 6, 'stage-1i generated courses');
    tc.verifyEqual(numel(ctx.tracks.(ev{1})), numel(K.slug));
    for k = find(strcmp(K.kind, 'real'))
        tc.verifyFalse(isfield(ctx.tracks.(ev{1}){k}, 'meta'), 'JSON meta stripped (not hashed)');
        tc.verifyEqual(ctx.tracks.(ev{1}){k}.info.slug, K.slug{k});
    end
end
tc.verifyTrue(all(~ctx.tracks.autocross{1}.closed), 'real AX courses run open');
tc.verifyTrue(ctx.tracks.endurance{1}.closed, 'real END courses are closed laps');
% the reference car is the default and recorded
tc.verifyEqual(ctx.transfer.refCar.name, 'carMR002Eref()');
tc.verifyEqual(numel(ctx.transfer.refCar.hash), 16);
end

function testCourseTminPositiveAndSpecific(tc)
ctx = tc.TestData.ctx; tr = ctx.transfer;
for ev = {'autocross', 'endurance'}
    K = ctx.courses.(ev{1}); T = ctx.courseTmin.(ev{1}); n = numel(K.slug);
    tc.verifyTrue(all(isfinite(T) & T > 0), [ev{1} ' Tmin positive']);
    tc.verifyEqual(numel(unique(round(T, 6))), n, [ev{1} ' Tmin course-specific (all different)']);
    tc.verifyEqual(T, K.length_m ./ K.vWin_mps, 'RelTol', 1e-12, 'Tmin = L / vWin');
    tc.verifyTrue(all(K.vRef_mps > 5 & K.vRef_mps < 30), 'reference speeds in a plausible FS range (m/s)');
    r = 1; if strcmp(ev{1}, 'autocross'), r = tr.main.axSpeedRatio; end
    tc.verifyEqual(K.vWin_mps, tr.main.vAnchorEND_mps * r * K.vRef_mps / tr.vRefPoolEND_mps, 'RelTol', 1e-12, 'vWin formula');
    rs = 1; if strcmp(ev{1}, 'autocross'), rs = tr.stretch.axSpeedRatio; end
    tc.verifyEqual(K.stretchVWin_mps, tr.stretch.vAnchorEND_mps * rs * K.vRef_mps / tr.vRefPoolEND_mps, 'RelTol', 1e-12);
    tc.verifyEqual(ctx.stretch.courseTmin.(ev{1}), K.length_m ./ K.stretchVWin_mps, 'RelTol', 1e-12);
    tc.verifyTrue(all(ctx.stretch.courseTmin.(ev{1}) < T), 'FSG26 EV stretch is faster than FSAA26 CV on every course');
end
% the MR002E reference speeds against the coordinator's lap_sim check (loose: the chain here has the scoring
% conventions and no ayCalibration; only the RATIOS enter Tmin)
ref = struct('fsg2023_layout', 15.52, 'fsaea2011_endurance', 14.84, 'fsaem2014_endurance', 17.47, 'fsaen2012_endurance', 17.46, 'fsg2010_endurance', 16.10);
E = ctx.courses.endurance; f = fieldnames(ref); vr = nan(1, numel(f)); vc = vr;
for k = 1:numel(f), i = strcmp(E.slug, f{k}); if any(i), vc(k) = E.vRef_mps(i); vr(k) = ref.(f{k}); end, end
fprintf('STEP1B vRef END here %s vs coordinator %s m/s\n', mat2str(vc, 4), mat2str(vr, 4));
tc.verifyEqual(vc / mean(vc), vr / mean(vr), 'RelTol', 0.05, 'reference-speed RATIOS within 5 % of the coordinator''s lap_sim check');
end

function testPoolWinnerSpeedIsFsaaAverage(tc)
ctx = tc.TestData.ctx; E = ctx.courses.endurance; tr = ctx.transfer;
real = strcmp(E.kind, 'real');
tc.verifyEqual(sum(E.poolWeight), 1, 'AbsTol', 1e-12);
tc.verifyEqual(E.poolWeight(~real), zeros(1, sum(~real)), 'generated courses are not in the anchor pool');
Tend = tc.TestData.cvCsv.tmin_s(ismember(lower(strtrim(tc.TestData.cvCsv.event)), {'end', 'endurance', 'endu'}));
vF = 22000 / Tend;
tc.verifyEqual(sum(E.poolWeight .* E.vWin_mps), vF, 'AbsTol', 1e-6, 'pool-weighted winner speed = 22 km / T_END');
tc.verifyEqual(sum(E.poolWeight .* E.vWin_mps), 16.34, 'AbsTol', 0.005, '16.34 m/s');
tc.verifyEqual(tr.main.vWinPoolEND_mps, vF, 'AbsTol', 1e-9);
tc.verifyEqual(tr.vRefPoolEND_mps, sum(E.poolWeight .* E.vRef_mps), 'RelTol', 1e-14);
% index.csv pool weights (fsg2023_layout 2, the other tier-A endurance courses 1)
I = tc.TestData.index; I = I(I.ensemble_tier == "A" & (I.use_as == "endurance" | I.use_as == "both"), :);
for k = 1:height(I)
    tc.verifyEqual(E.poolWeight(strcmp(E.slug, I.slug(k))), I.weight_in_real_pool(k) / sum(I.weight_in_real_pool), 'AbsTol', 1e-14);
end
% scoring weights: real share = realWeight, generated share = 1 - realWeight, equal within the generated set
for ev = {'autocross', 'endurance'}
    K = ctx.courses.(ev{1}); r = strcmp(K.kind, 'real');
    tc.verifyEqual(sum(K.weight(r)), ctx.realWeight, 'AbsTol', 1e-12);
    tc.verifyEqual(K.weight(~r), (1 - ctx.realWeight) / sum(~r) * ones(1, sum(~r)), 'AbsTol', 1e-15);
    tc.verifyEqual(K.weight(r), ctx.realWeight * K.poolWeight(r), 'AbsTol', 1e-15);
end
% stretch anchor: 22 km / FSG26 EV endurance
St = tc.TestData.stCsv.tmin_s(ismember(lower(strtrim(tc.TestData.stCsv.event)), {'end', 'endurance', 'endu'}));
tc.verifyEqual(sum(E.poolWeight .* E.stretchVWin_mps), 22000 / St, 'AbsTol', 1e-6);
tc.verifyEqual(ctx.stretch.Tmin(1:2), [3.369 4.678]);
end

function testAxSpeedRatioDefaultsAndEvidence(tc)
tr = tc.TestData.ctx.transfer;
tc.verifyEqual(tr.main.axSpeedRatio, 0.99, 'default r_AX (FSAA AX course length not given)');
tc.verifyEqual(tr.stretch.axSpeedRatio, 0.99);
tc.verifyEqual(tr.axSpeedRatioEvidence.sameLayoutFSG26_median, 0.99);
tc.verifyEqual(tr.axSpeedRatioEvidence.separateLayoutsLibrary_median, 0.86);
tc.verifyEqual(tr.diagnostics.impliedFsaaAxCourseLength_m, 0.99 * tr.main.vAnchorEND_mps * 49.515, 'RelTol', 1e-12);
tc.verifyEqual(tr.diagnostics.impliedFsaaAxCourseLength_m, 800.9, 'AbsTol', 0.1, '~0.8 km');
tc.verifyEqual(tr.enduranceDistance_m, 22000);
tc.verifyEqual(tc.TestData.ctx.efficiency.raceDistance_m, 22000);
end

function testPmaxFromCsv(tc)
ctx = tc.TestData.ctx; P = tc.TestData.pmCsv; ev = lower(regexprep(P.event, '[^A-Za-z]', ''));
pm = @(n) P.pmax(strcmp(ev, n));
tc.verifyEqual(ctx.Pmax.dynamic, [pm('acceleration'), pm('skidpad'), pm('autocross'), pm('endurance')], 'dynamic Pmax = CSV');
tc.verifyEqual(ctx.Pmax.efficiency, pm('efficiency'), 'Efficiency Pmax = CSV');
tc.verifyEqual(ctx.Pmax.dynamic, [75 75 100 325], 'FSAA 2026 handbook maxima');
tc.verifyEqual(ctx.Pmax.efficiency, 100);
tc.verifyEqual(ctx.Pmax.static.BusinessPlan, 75); tc.verifyEqual(ctx.Pmax.static.CostManufacturing, 100);
tc.verifyEqual(ctx.Pmax.static.EngineeringDesign, 150);
tc.verifyEqual(ctx.stretch.Pmax, [50 50 100 250], 'stretch: FS 2027 Table 1');
tc.verifyEqual(ctx.rules.PminFraction, [0.05 0.05 0.1 0.1]);
end

function testPointsAtTminAndTmax(tc)
% a car exactly at Tmin on every course scores Pmax per event; at Tmax (and slower) Pmin = fraction x Pmax
ctx = tc.TestData.ctx; Pm = ctx.Pmax.dynamic; f = ctx.rules.TmaxFactor; pf = ctx.rules.PminFraction;
at = @(s) struct('accel_s', s(1) * ctx.Tmin(1), 'skidpad_s', s(2) * ctx.Tmin(2), ...
    'autocross_s', s(3) * ctx.courseTmin.autocross, 'endurance_s', s(4) * ctx.courseTmin.endurance);
R = fsScoreTimes(at([1 1 1 1]), ctx);
tc.verifyEqual(R.perEventUncapped, Pm, 'AbsTol', 1e-9, 'at Tmin: Pmax per event');
tc.verifyEqual(R.perEventCapped, Pm, 'AbsTol', 1e-9);
tc.verifyEqual(R.totalCapped, 575, 'AbsTol', 1e-9, '75 + 75 + 100 + 325');
tc.verifyEqual(R.courses.endurance.pointsUncapped, Pm(4) * ones(size(ctx.courseTmin.endurance)), 'AbsTol', 1e-9);
R = fsScoreTimes(at(f), ctx);
tc.verifyEqual(R.perEventUncapped, pf .* Pm, 'AbsTol', 1e-9, 'at Tmax: Pmin');
tc.verifyEqual(R.perEventUncapped(4), 32.5, 'AbsTol', 1e-9, 'FSAA Endurance Pmin 32.5');
R = fsScoreTimes(at(2 * f), ctx);
tc.verifyEqual(R.perEventUncapped, pf .* Pm, 'AbsTol', 1e-9, 'slower than Tmax: floored at Pmin');
% faster than Tmin: uncapped above Pmax, capped at Pmax
R = fsScoreTimes(at(0.95 * [1 1 1 1]), ctx);
tc.verifyTrue(all(R.perEventUncapped > Pm)); tc.verifyEqual(R.perEventCapped, Pm, 'AbsTol', 1e-9);
% stretch: at its own Tmin the stretch scores Table 1
S = struct('accel_s', ctx.stretch.Tmin(1), 'skidpad_s', ctx.stretch.Tmin(2), ...
    'autocross_s', ctx.stretch.courseTmin.autocross, 'endurance_s', ctx.stretch.courseTmin.endurance);
R = fsScoreTimes(S, ctx);
tc.verifyEqual(R.stretch.perEventUncapped, [50 50 100 250], 'AbsTol', 1e-9);
tc.verifyEqual(R.stretch.perEventCapped, [50 50 100 250], 'AbsTol', 1e-9);
% Efficiency takes ctx Pmax (100): EF = EFmin on every course -> 100 (EFmin set on a copy; fsScoreTimes does not seal)
c2 = ctx; c2.efficiency.EFmin = 4.0857e6;
tm = at([1 1 1 1]); Lm = ctx.courses.endurance.length_m; nL = round(22000 ./ Lm);
tm.enduranceLapLength_m = Lm; tm.enduranceFuel_kg = c2.efficiency.EFmin ./ (tm.endurance_s .* nL).^2 ./ nL;
R = fsScoreTimes(tm, c2, true);
tc.verifyEqual(R.efficiency.uncapped, 100, 'AbsTol', 1e-9, 'Efficiency at EFmin = ctx Pmax');
tc.verifyEqual(R.efficiency.Pmax, 100);
tc.verifyError(@() fsScoreTimes(at([1 1 1 1]), c2, true), 'fsScoreTimes:efficiency');
tc.verifyError(@() fsScoreTimes(at([1 1 1 1]), ctx, true), 'fsScoreCar:efficiency');
bad = at([1 1 1 1]); bad.endurance_s(end) = NaN;
tc.verifyError(@() fsScoreTimes(bad, ctx), 'fsScoreTimes:times');
bad = at([1 1 1 1]); bad.autocross_s = bad.autocross_s(1:end - 1);
tc.verifyError(@() fsScoreTimes(bad, ctx), 'fsScoreTimes:times');
end

function testPublishedFsaaScoresReproduced(tc)
% FSAA 2026 CV preliminary results v2: 2nd places and the slowest classified, Pmax [75 75 100 325], efficiency 100
Tmin = [3.831 5.044 49.515 1346.517]; Pm = [75 75 100 325];
[~, per] = fsScore2027([3.890 5.088 49.734 1461.587; 6.267 7.095 61.517 2437.493], Tmin, Pm);
tc.verifyEqual(per(1, :), [71.9 71.5 98.0 233.6], 'AbsTol', 0.06, 'Race UP accel, UniBo skid / AX, PGRacing END');
tc.verifyEqual(per(2, :), [4.3 3.8 24.0 32.5], 'AbsTol', 0.06, 'MES accel, UFV skid, FH Dortmund AX, MES END (Pmin)');
EFmin = 1451.587^2 * 1.939;   % PGRacing, 98 RON (best EF)
[Pe, EF] = fsEfficiency2027([1451.587 1744.014 1672.629], [1.939 2.095 2.114], EFmin, 100);
tc.verifyEqual(Pe, [100 19.4 30.6], 'AbsTol', 0.12, 'PGRacing, CULS, UeMotorsport');
tc.verifyEqual(EF(1), EFmin);
% the default signatures are unchanged (bit for bit)
T = [3.9 5.1 60 1500]; Tm = [3.369 4.678 55 1300];
[Pa, pa] = fsScore2027(T, Tm); [Pb, pb] = fsScore2027(T, Tm, [50 50 100 250]);
tc.verifyTrue(isequal(Pa, Pb) && isequal(pa, pb), 'fsScore2027 default Pmax = Table 1 exactly');
tc.verifyTrue(isequal(fsEfficiency2027(1500, 3, 6e6), fsEfficiency2027(1500, 3, 6e6, 75)));
tc.verifyError(@() fsScore2027(T, Tm, [50 50 100]), 'fsScore2027:Pmax');
end

function testTransferArithmetic(tc)
% synthetic: pool of two END courses (weights 2/3, 1/3), one generated; one AX course
en = struct('length_m', [1000 800 900], 'vRef_mps', [16 14 15], 'poolWeight', [2/3 1/3 0]);
ax = struct('length_m', 800, 'vRef_mps', 15);
[TA, TE, I] = fsTminTransfer(16.5, 0.99, ax, en);
vp = 2/3 * 16 + 1/3 * 14;
tc.verifyEqual(I.vRefPool_mps, vp, 'RelTol', 1e-15);
tc.verifyEqual(TE, en.length_m ./ (16.5 * en.vRef_mps / vp), 'RelTol', 1e-15);
tc.verifyEqual(TA, 800 / (16.5 * 0.99 * 15 / vp), 'RelTol', 1e-15);
tc.verifyEqual(I.vWinPoolEND_mps, 16.5, 'AbsTol', 1e-12);
tc.verifyError(@() fsTminTransfer(16.5, 0.99, ax, setfield(en, 'poolWeight', [0.5 0.4 0])), 'fsTminTransfer:poolWeight'); %#ok<SFLD>
tc.verifyError(@() fsTminTransfer(-1, 0.99, ax, en), 'fsTminTransfer:args');
tc.verifyError(@() fsTminTransfer(16.5, 0.99, ax, setfield(en, 'vRef_mps', [16 14])), 'fsTminTransfer:args'); %#ok<SFLD>
end

function testOptionErrors(tc)
tc.verifyError(@() buildScoringContext(struct('realWeight', 1.5)), 'buildScoringContext:opts');
tc.verifyError(@() buildScoringContext(struct('axSpeedRatio', 0.9, 'fsaaAxCourseLength_m', 800)), 'buildScoringContext:opts');
tc.verifyError(@() buildScoringContext(struct('realTiers', 5)), 'buildScoringContext:opts');
tc.verifyError(@() buildScoringContext(struct('bogus', 1)), 'buildScoringContext:opts');
tc.verifyError(@() buildScoringContext(struct('pmaxFile', 'data/scoring/none.csv')), 'buildScoringContext:pmax');
end

function testHashChangesWithWeightAndCourse(tc)
ctx = tc.TestData.ctx;
c = ctx; c.realWeight = 0.4;
tc.verifyNotEqual(scoringContextHash(c), ctx.hash, 'realWeight changes the hash');
c = ctx; c.courses.endurance.weight(1) = c.courses.endurance.weight(1) + 1e-6;
tc.verifyNotEqual(scoringContextHash(c), ctx.hash, 'a course weight changes the hash');
c = ctx; c.tracks.endurance{1}.kappa(10) = c.tracks.endurance{1}.kappa(10) + 1e-4;
tc.verifyNotEqual(scoringContextHash(c), ctx.hash, 'a real course point changes the hash');
c = ctx; c.courseTmin.autocross(1) = c.courseTmin.autocross(1) + 1e-3;
tc.verifyNotEqual(scoringContextHash(c), ctx.hash, 'a course Tmin changes the hash');
c = ctx; c.Pmax.dynamic(4) = 250;
tc.verifyNotEqual(scoringContextHash(c), ctx.hash, 'Pmax changes the hash');
c = ctx; c.provenance.builtAt = 'another day';
tc.verifyEqual(scoringContextHash(c), ctx.hash, 'provenance is not hashed');
% rebuilds: same inputs -> same hash; another realWeight and the FSAA-own AX ratio -> another hash and the weights
t = tic; again = buildScoringContext(); t1 = toc(t);
tc.verifyEqual(again.hash, ctx.hash, 'two default builds give the same hash');
t = tic; alt = buildScoringContext(struct('realWeight', 0.25, 'fsaaAxCourseLength_m', 800, 'name', 'FS2027_ctx_v2_test')); t2 = toc(t);
fprintf('STEP1B rebuilds %.0f s / %.0f s; alt hash %s\n', t1, t2, alt.hash);
tc.verifyNotEqual(alt.hash, ctx.hash);
r = strcmp(alt.courses.endurance.kind, 'real');
tc.verifyEqual(sum(alt.courses.endurance.weight(r)), 0.25, 'AbsTol', 1e-12);
tc.verifyEqual(alt.transfer.main.axSpeedRatio, (800 / 49.515) / alt.transfer.main.vAnchorEND_mps, 'RelTol', 1e-12);
tc.verifyEqual(alt.courseTmin.endurance, ctx.courseTmin.endurance, 'RelTol', 1e-12, 'END Tmin does not depend on realWeight');
tc.verifyEqual(alt.courseTmin.autocross ./ ctx.courseTmin.autocross, ...
    (0.99 / alt.transfer.main.axSpeedRatio) * ones(size(ctx.courseTmin.autocross)), 'RelTol', 1e-12, 'AX Tmin scales with 1 / r_AX');
end

function testScoreBaselineCarOnCvContext(tc)
% end to end: the MR002F baseline car, fidelity qss, against the default context
ctx = tc.TestData.ctx; car = baselineCar(tc.TestData.root);
S = fsScoreCar(car, ctx, 'qss');
fprintf('STEP1B qss on %s: capped %.3f pts %s (uncapped %.3f %s); stretch capped %.3f %s; bars %s; %.0f s\n', ctx.name, ...
    S.pointsCapped.total, mat2str(S.pointsCapped.perEvent, 6), S.pointsUncapped.total, mat2str(S.pointsUncapped.perEvent, 6), ...
    S.stretch.pointsCapped.total, mat2str(S.stretch.pointsCapped.perEvent, 6), mat2str(S.bars), S.timing.total_s);
for ev = {'autocross', 'endurance'}
    C = S.courses.(ev{1});
    fprintf('STEP1B   %s t %s s, Tmin %s s, P %s\n', ev{1}, mat2str(C.t_s, 5), mat2str(C.Tmin_s, 5), mat2str(C.pointsUncapped, 4));
end
tc.verifyEqual(S.scoringMode, 'perCourse');
tc.verifyTrue(all(isfinite([S.pointsUncapped.perEvent, S.pointsCapped.perEvent, S.stretch.pointsCapped.perEvent])));
tc.verifyLessThanOrEqual(S.pointsCapped.perEvent, [75 75 100 325] + 1e-12);
tc.verifyLessThanOrEqual(S.pointsCapped.perEvent, S.pointsUncapped.perEvent + 1e-12);
tc.verifyLessThanOrEqual(S.stretch.pointsCapped.perEvent, [50 50 100 250] + 1e-12);
tc.verifyEqual(S.pointsCapped.Pmax, [75 75 100 325]);
for ev = {'autocross', 'endurance'}
    C = S.courses.(ev{1}); k = find(strcmp(ev{1}, {'autocross', 'endurance'})) + 2;
    tc.verifyEqual(S.pointsUncapped.perEvent(k), sum(C.weight .* C.pointsUncapped), 'RelTol', 1e-12);
    tc.verifyEqual(S.pointsCapped.perEvent(k), sum(C.weight .* min(C.pointsUncapped, S.pointsCapped.Pmax(k))), 'RelTol', 1e-12);
    tc.verifyEqual(C.Tmin_s, ctx.courseTmin.(ev{1}));
end
tc.verifyTrue(isnan(S.pointsCapped.efficiency), 'no EFmin in the default context: Efficiency not scored');
end

% ---------------------------------------------------------------------------------------------------------- helpers
function car = baselineCar(root)
% the car of tests/baseline/makeBaseline.m lines 21-27 ('score' part), as in test_fsScoreCar
rep = fullfile(root, 'reports', 'MR002F');
car0 = applyFundamentals(mr005fAero(carMR002Eref()));
F = load(fullfile(rep, 'solve_front_car_r77_act75v3.mat'), 'hp'); R = load(fullfile(rep, 'solve_rear_car_r78_act65v3.mat'), 'hp');
c0d = car0; if isfield(c0d, 'derived'), c0d = rmfield(c0d, 'derived'); end; c0d = carDerive(c0d);
kw = [c0d.derived.wheelRateFront_Npmm, c0d.derived.wheelRateRear_Npmm];
car = matchSprings(mr005fSetFront(car0, F.hp, R.hp), kw);
end
