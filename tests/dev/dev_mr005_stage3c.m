% dev_mr005_stage3c (4 Nov 2026): MR005 STEP 3c - choose the tube-size count, feed the frame back into the car, write the
% frame / CAD package tables, and the benchmark.
% SKU RULE (user, 4 Nov: "minimize number of tube sizes"): the FEWEST distinct sizes whose frame scores within 0.25 FS
% points of the best frame of the sweep (0.25 = optimizeFrameMembers' own mergeTol_pts: below it a size merge is taken
% anyway). Every (family, count) of the sweep is reported with its mass and points, so the team sees what each size buys.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005'); o3 = fullfile(root, 'reports', 'MR003');
fprintf('MR005 stage 3c start %s\n', datestr(now));
A = load(fullfile(out, 'stage3a.mat')); Ly = load(fullfile(out, 'MR005_layout.mat'));
F = dir(fullfile(out, 'frame_*_sku*.mat')); rows = cell(0, 8); Rs = {};
for q = 1:numel(F)
    D = load(fullfile(out, F(q).name)); Rs{end + 1} = D; %#ok<SAGROW>
    rows(end + 1, :) = {D.fam, D.k, height(D.R.skus), D.R.mass_kg, D.R.Kcar_NmPerDeg, numel(D.R.stuck), D.R.pointsDelta, strjoin(D.R.skus.sku', ' | ')}; %#ok<SAGROW>
end
SW = cell2table(rows, 'VariableNames', {'family', 'maxSkus', 'nSkus', 'tube_kg', 'K_NmPerDeg', 'stuck', 'pointsVsBaseline', 'sizes'});
SW = sortrows(SW, {'family', 'maxSkus'}); disp(SW); writetable(SW, fullfile(out, 'MR005_sku_sweep.csv'));
% the FEWEST sizes within 0.25 pts of the sweep's best; stuck members (no catalogue size passes) disqualify a frame if any has none
SWs = SW; if any(SW.stuck == 0), elig = SW.stuck == 0; else, elig = SW.stuck == min(SW.stuck); end
Pbest = max(SW.pointsVsBaseline(elig)); okk = find(elig & SW.pointsVsBaseline >= Pbest - 0.25);
[~, o] = sortrows([SW.nSkus(okk), -SW.pointsVsBaseline(okk)]); j = okk(o(1));
fj = strcmp(cellfun(@(d) d.fam, Rs, 'UniformOutput', false), SW.family{j}) & cellfun(@(d) d.k, Rs) == SW.maxSkus(j); D = Rs{find(fj, 1)}; R = D.R;
fprintf('SKU PICK: %s, %d sizes (%s): %.2f kg tubes, %+.2f pts vs baseline (best of sweep %+.2f)\n', D.fam, height(R.skus), SW.sizes{j}, R.mass_kg, R.pointsDelta, Pbest);
disp(R.skus); disp(R.braces); disp(R.mountFlags(R.mountFlags.needsBracket, :)); disp(R.notes');
writetable(R.members, fullfile(out, 'MR005_tube_schedule.csv')); writetable(R.skus, fullfile(out, 'MR005_tube_order.csv'));
if ~isempty(R.braces), writetable(R.braces(:, {'pair', 'loadPoint', 'host', 'toMember', 'length_mm', 'score'}), fullfile(out, 'MR005_mount_braces.csv')); end
writetable(R.mountFlags, fullfile(out, 'MR005_mount_flags.csv'));
ER = R.elementRatios; rm = max([ER.static, ER.buckling, ER.fatigue], [], 2); [~, o] = sort(rm, 'descend'); o = o(1:min(15, numel(o)));
Xn = R.FM.X; En = R.FM.E; elName = R.FM.members.name(R.FM.elMember);
kind = repmat({'static'}, numel(o), 1); kind(ER.buckling(o) >= max(ER.static(o), ER.fatigue(o))) = {'buckling'}; kind(ER.fatigue(o) >= max(ER.static(o), ER.buckling(o))) = {'fatigue'};
HS = table(elName(o), round(Xn(En(o, 1), :)), round(Xn(En(o, 2), :)), round(ER.static(o), 2), round(ER.buckling(o), 2), round(ER.fatigue(o), 2), kind, ER.staticCase(o), ...
    'VariableNames', {'member', 'nodeA_mm', 'nodeB_mm', 'staticRatio', 'bucklingRatio', 'fatigueRatio', 'governs', 'staticCase'});
disp(HS); writetable(HS, fullfile(out, 'MR005_FEA_hotspots.csv'));
% FS T 3.2.1 Table 2: every rule-class member against its minimum (no OD minimum, no rounding tolerance in FS)
Mm = R.members(~R.members.removed & ismember(R.members.ruleClass, {'A', 'B', 'C'}), :);
mins = containers.Map({'A', 'B', 'C'}, {[2.0 173 11320], [1.2 119 8509], [1.2 91 6695]}); ses = cell(height(Mm), 10);
for k = 1:height(Mm)
    m = mins(Mm.ruleClass{k}); Dd = Mm.od_mm(k); t = Mm.wall_mm(k); Aa = pi / 4 * (Dd^2 - (Dd - 2 * t)^2); I = pi / 64 * (Dd^4 - (Dd - 2 * t)^4);
    ses(k, :) = {Mm.member{k}, Mm.ruleClass{k}, Mm.sku{k}, Dd, t, Aa, I, m(2), m(3), t >= m(1) - 1e-9 && Aa >= m(2) && I >= m(3)};
end
SES = cell2table(ses, 'VariableNames', {'member', 'class', 'sku', 'od_mm', 'wall_mm', 'A_mm2', 'I_mm4', 'Amin_mm2', 'Imin_mm4', 'pass'});
writetable(SES, fullfile(out, 'MR005_SES_tubes.csv')); fprintf('FS T 3.2.1 tube table: %d of %d rule-class members pass\n', nnz(SES.pass), height(SES));
if ~all(SES.pass), disp(SES(~SES.pass, :)); warning('a rule-class member is below its FS T 3.2.1 minimum'); end
% gusset allowance (MR005 final, FAT 71 basis): a pair of 2 mm triangular gussets, 40 x 40 mm legs, per reinforced node =
% 2 x 0.5 x 40 x 40 x 2 mm3 x 7.85e-6 kg/mm3 = 25 g; ~40 nodes (every joint of the fatigue / hotspot members) -> 1.0 kg
gus = 0; if getfield_or(A.ctxF.FS, 'FAT', 45) > 45, gus = 1.0; end
frame = struct('dMass_kg', R.mass_kg - R.baseline.mass_kg + gus, 'K_NmPerDeg', R.Kcar_NmPerDeg, 'tubeMass_kg', R.mass_kg, 'gusset_kg', gus, ...
    'label', sprintf('MR005 members (%s, %d SKUs, %d braces), %s', R.family, height(R.skus), height(R.braces) / 2, datestr(now, 'yyyy-mm-dd HH:MM')));
save(fullfile(out, 'MR005_frame.mat'), 'frame', 'R', 'SW');
car5 = carMR005(); [p5, T5, A5, per5] = mr005Score(car5);
fprintf('MR005 with its frame: %.1f kg car, K %.0f N m/deg -> %.2f FS points %s, times %s, bars %s\n', car5.mass.total_kg, car5.chassis.torsionalStiffness_NmPerDeg, p5, mat2str(per5, 4), mat2str(T5, 5), mat2str(round(A5)));
% the CAD variables: SKU / brace rows appended to the exported file
appendCadVariables(A.vf, R);
P5 = massProperties(car5); writetable(P5.table, fullfile(out, 'MR005_mass_table.csv'));
X = A.X; V = containers.Map(X.vars(:, 1), X.vars(:, 2)); g = @(n) [V([n '_X']) V([n '_Y']) V([n '_Z'])];
M = {}; tb = X.tabs;
for k = 1:height(tb), M(end + 1, :) = {tb.pickup{k}, tb.hardpoint(k, :), tb.tube{k}, sprintf('tab %.1f mm', tb.tab_mm(k))}; end %#ok<SAGROW>
for n = {'FBCP', 'RBCP'}, M(end + 1, :) = {[n{1} ' (rocker pivot)'], g(n{1}), 'see tab list', 'ranked actuation solve'}; end %#ok<SAGROW>
for n = {'FDCP', 'RDCP'}, M(end + 1, :) = {[n{1} ' (damper chassis eye)'], g(n{1}), 'see tab list', 'ranked actuation solve, Ohlins TTX25 MkII'}; end %#ok<SAGROW>
for n = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'}, M(end + 1, :) = {[n{1} ' (engine mount)'], g(n{1}), 'engine laterals', 'team CAD mounts moved with the engine block'}; end %#ok<SAGROW>
M(end + 1, :) = {'DIFF centre', [V('DIFF_X') V('DIFF_Y') V('DIFF_Z')], 'carrier structure -> rear-post nodes', 'chain pull into nodes (OPT_DIFF_NODES)'};
MP = cell2table(M(:, [1 3 4]), 'VariableNames', {'mount', 'member', 'source'}); Pm = cell2mat(M(:, 2));
MP.X = Pm(:, 1); MP.Y = Pm(:, 2); MP.Z = Pm(:, 3); MP = MP(:, {'mount', 'X', 'Y', 'Z', 'member', 'source'}); writetable(MP, fullfile(out, 'MR005_mounting_points.csv'));
tf = endsWith(X.vars(:, 1), '_TFX'); tn = erase(X.vars(tf, 1), '_TFX');
Ptab = cell2mat(cellfun(@(n) [V([n '_TFX']) V([n '_TFY']) V([n '_TFZ'])], tn, 'UniformOutput', false));
Wf = weldabilityCheck(Ly.S, struct('tabs', Ptab, 'tabNames', {tn})); writetable(Wf, fullfile(out, 'MR005_weldability.csv'));
try
    [Pe, info] = packagingEnvelopes(Ly.S, car5, struct('massTable', P5.table));
    Te = table(Pe.name, Pe.size_mm, Pe.lo, Pe.hi, Pe.centre, Pe.shift_mm, Pe.region, Pe.note, 'VariableNames', {'name', 'size_mm', 'lo', 'hi', 'centre', 'shift_mm', 'region', 'basis'});
    writetable(Te, fullfile(out, 'MR005_envelopes.csv')); fprintf('envelopes: %d placed, free behind the firewall %.1f L\n', nnz(~any(isnan(Pe.lo), 2)), info.freeBehindFW_L);
    fid = fopen(A.vf, 'a');
    for i = 1:height(Pe)
        if any(isnan(Pe.lo(i, :))), continue, end
        nmx = upper(regexprep(Pe.name{i}, '\W+', '_')); axn = 'XYZ';
        for a = 1:3, fprintf(fid, '"ENV_%s_%s0" = %.4f\n"ENV_%s_%s1" = %.4f\n', nmx, axn(a), Pe.lo(i, a), nmx, axn(a), Pe.hi(i, a)); end
    end
    fclose(fid);
catch err
    fprintf('envelopes failed: %s\n', err.message);
end
% the Design page reads <NAME>_layout.mat (S, B, car) - already written by stage 1; <NAME>_benchmark.csv / stage1j.mat below
% ---- benchmark: as designed + like-for-like (bench_*.mat from dev_mr005_bench) ----
bn = {'MR002E', 'MR003', 'MR004'}; bt = cell(0, 5);
for k = 1:numel(bn)
    f = fullfile(out, sprintf('bench_%s.mat', bn{k}));
    if isfile(f), Bm = load(f); bt(end + 1, :) = {bn{k}, Bm.Pd, Bm.Pu, Bm.Pl, Bm.mass(end)}; else, bt(end + 1, :) = {bn{k}, NaN, NaN, NaN, NaN}; end %#ok<SAGROW>
end
bt(end + 1, :) = {'MR005 (design: gusseted nodes, FAT 71)', p5, NaN, NaN, car5.mass.total_kg};
if isfile(fullfile(out, 'lfl45.mat')), L45 = load(fullfile(out, 'lfl45.mat')); bt(end + 1, :) = {'MR005 like-for-like (plain joints, FAT 45)', NaN, NaN, L45.P, L45.m}; end
VB = cell2table(bt, 'VariableNames', {'car', 'asDesigned', 'withUnsprungModel', 'likeForLike', 'mass_kg'}); disp(VB);
writetable(VB, fullfile(out, 'MR005_benchmark.csv'));
disp(VB);
J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin; T3 = T5; save(fullfile(out, 'stage1j.mat'), 'Tmin', 'T3');   % the app's Points tab
save(fullfile(out, 'stage3c.mat'), 'SW', 'R', 'p5', 'T5', 'A5', 'per5', 'VB', 'HS', 'SES', 'MP');
% one JSON summary for the CAD-package document
try
Sx = Ly.S; d5 = carDerive(car5); dv = d5.derived;
J5 = struct('points', p5, 'perEvent', per5, 'times', T5, 'bars', A5, 'mass_kg', car5.mass.total_kg, 'frontFrac', P5.frontFraction, ...
    'cgH_mm', 1000 * P5.cgHeight_m, 'wheelbase_mm', 1000 * car5.geometry.wheelbase_m, 'K_NmPerDeg', car5.chassis.torsionalStiffness_NmPerDeg, ...
    'tube_kg', R.mass_kg, 'nSku', height(R.skus), 'skus', {R.skus.sku'}, 'family', R.family, 'stuck', {R.stuck'}, 'nBraces', height(R.braces) / 2, ...
    'stations', struct('FH_X', Sx.fh.x, 'MH_X', Sx.mh.x, 'MH_lean', Sx.mh.lean, 'post_X', Sx.post.x, 'bulkhead_X', Sx.bh.x, 'diff_X', Sx.diff.x), ...
    'pick', A.best, 'LLTD', dv.LLTD_front, 'rideFreq', [dv.rideFreqFront_Hz dv.rideFreqRear_Hz], 'springs', [car5.setup.springRateFront_Npmm car5.setup.springRateRear_Npmm], ...
    'rcHeight_mm', 1000 * [dv.rcHeightFront_m dv.rcHeightRear_m], 'rulesFailed', A.RRu.nFailed);
fid = fopen(fullfile(out, 'MR005_summary.json'), 'w'); fprintf(fid, '%s', jsonencode(J5, 'PrettyPrint', true)); fclose(fid);
catch err
    fprintf('summary JSON failed: %s\n', err.message);
end
fprintf('STAGE3C DONE %s\n', datestr(now));

function appendCadVariables(vf, R)
% = dev_mr004_stage3's: SKU<n>_OD / _WALL (n = 1..N_SKU, light -> heavy), SKU_<MEMBER> = n, BRACE<k>_* (left side)
Mt = R.members(~R.members.removed & ~strcmp(R.members.sku, 'engine'), :);
[u, ~, iu] = unique(Mt.sku, 'stable'); odu = accumarray(iu, Mt.od_mm, [], @max); wu = accumarray(iu, Mt.wall_mm, [], @max);
[~, o] = sort(odu .^ 2 - (odu - 2 * wu) .^ 2); rank = zeros(numel(u), 1); rank(o) = 1:numel(u);
fid = fopen(vf, 'a'); fprintf(fid, '"N_SKU" = %d\n', numel(u));
for k = 1:numel(u), fprintf(fid, '"SKU%d_OD" = %.4f\n"SKU%d_WALL" = %.4f\n', rank(k), odu(k), rank(k), wu(k)); end
key = @(s) upper(regexprep(regexprep(s, '_[LR]$', ''), '\W+', '_')); done = {};
for k = 1:height(Mt)
    kk = key(Mt.member{k}); if any(strcmp(done, kk)), continue, end
    done{end + 1} = kk; fprintf(fid, '"SKU_%s" = %d\n', kk, rank(iu(k))); %#ok<AGROW>
end
Rm = R.members(R.members.removed & ~R.members.brace, :);
for k = 1:height(Rm), kk = key(Rm.member{k}); if ~any(strcmp(done, kk)), done{end + 1} = kk; fprintf(fid, '"SKU_%s" = 0\n', kk); end, end %#ok<AGROW>
for cl = {'A', 'B', 'C', 'NS'}
    m = strcmp(Mt.ruleClass, cl{1}); if ~any(m), continue, end
    [uu, ~, ic] = unique(Mt.sku(m)); [~, im] = max(accumarray(ic, 1));
    fprintf(fid, '"SKU_CLASS_%s" = %d\n', cl{1}, rank(find(strcmp(u, uu{im}), 1)));
end
B = R.braces; nb = 0;
if ~isempty(B)
    for k = 1:height(B)
        nb = nb + 1; a = B.from(k, :); b = B.to(k, :); s = Mt.sku(strcmp(regexprep(Mt.member, '_[LR]$', ''), B.pair{k}));
        si = 0; if ~isempty(s), si = rank(find(strcmp(u, s{1}), 1)); end
        fprintf(fid, '"BRACE%d_AX" = %.4f\n"BRACE%d_AY" = %.4f\n"BRACE%d_AZ" = %.4f\n"BRACE%d_BX" = %.4f\n"BRACE%d_BY" = %.4f\n"BRACE%d_BZ" = %.4f\n"BRACE%d_SKU" = %d\n', ...
            nb, a(1), nb, a(2), nb, a(3), nb, b(1), nb, b(2), nb, b(3), nb, si);
    end
end
fprintf(fid, '"N_BRACE" = %d\n', nb); fclose(fid);
end
