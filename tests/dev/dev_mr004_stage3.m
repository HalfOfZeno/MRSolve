% dev_mr004_stage3 (4 Nov 2026): MR004 STEP 3 - pick the corner solves (load-first within 0.5 % of the best FS points),
% export the CAD variables, optimise the frame members on the exported frame (legal + reliable first, then points), feed
% the frame mass and stiffness back into the car, re-score, and write the CAD package to reports/MR004/.
% Same scoring as MR003 (FS 2027 D 9.1.1, full aero, stage-1i surrogate context, FSG26 Tmin), so MR003 v3 and MR004 compare
% like for like. env MR004_PICK = 'front_x+rear_y' forces a pick; MR004_EXPORT_ONLY = 1 stops after the CAD package.
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR004'); o3 = fullfile(root, 'reports', 'MR003'); if ~isfolder(out), mkdir(out); end
fprintf('MR004 stage 3 start %s\n', datestr(now));
L = load(fullfile(o3, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(o3, 'stage1j.mat'), 'Tmin'); Tmin = J.Tmin;
fsP = @(c) mr003FsDirect(c, 'full', ctx, Vc, Tmin);
prep = @rigLim;
% ---------------------------------------------------------------- 1. corner solves -> pick
car0 = carMR004(struct('geometry', false, 'frame', false));
sv = struct(); dd = dir(fullfile(out, 'solve_*.mat'));
for q = 1:numel(dd)
    nmq = erase(erase(dd(q).name, 'solve_'), '.mat');
    if ~startsWith(nmq, {'front_', 'rear_'}), continue, end
    for once = 1
        f = fullfile(out, dd(q).name); iu_ = find(nmq == '_', 1); ax = {nmq(1:iu_ - 1)}; sd = {nmq(iu_ + 1:end)};
        if isfile(f)
            s = load(f); sv.(nmq) = s;
            fprintf('%s %s: feasible %d gMax %.3f bumpSteer %.3f rollCamber %.3f toeLink %.2f N/N\n', ax{1}, sd{1}, s.RR.feasible, s.RR.gMax, s.d1.bumpSteer, s.d1.rollCamber, s.d1.toeLinkRatio);
        end
    end
end
fF = fieldnames(sv); fronts = fF(startsWith(fF, 'front')); rears = fF(startsWith(fF, 'rear'));
pk = getenv('MR004_PICK'); if ~isempty(pk), pk = strsplit(pk, '+'); fronts = pk(1); rears = pk(2); fprintf('forced pick %s + %s\n', pk{:}); end
cmb = cell(0, 5);
for i = 1:numel(fronts)
    for j = 1:numel(rears)
        c = setGeo(car0, sv.(fronts{i}).hp, sv.(rears{j}).hp);
        p = fsP(prep(c)); ok = sv.(fronts{i}).RR.feasible && sv.(rears{j}).RR.feasible;
        fprintf('combo %-14s + %-12s feasible %d points %.2f\n', fronts{i}, rears{j}, ok, mean(p));
        cmb(end + 1, :) = {fronts{i}, rears{j}, ok, mean(p), max(sv.(fronts{i}).d1.toeLinkRatio, sv.(rears{j}).d1.toeLinkRatio)}; %#ok<SAGROW>
    end
end
C = cell2table(cmb, 'VariableNames', {'front', 'rear', 'feasible', 'points', 'maxToeLinkRatio'}); disp(C);
F = C(C.feasible, :); if isempty(F), F = C; warning('no feasible combination - taking the best infeasible one'); end
near = F(F.points >= max(F.points) * (1 - 0.005), :); [~, ib] = min(near.maxToeLinkRatio);
best = struct('f', near.front{ib}, 'r', near.rear{ib}, 'points', near.points(ib));
fprintf('PICK (load first): %s + %s, %.2f pts (best %.2f)\n', best.f, best.r, best.points, max(F.points));
hpFront = sv.(best.f).hp; hpRear = sv.(best.r).hp; label = sprintf('MR004 designed geometry (%s + %s), %s', best.f, best.r, datestr(now, 'yyyy-mm-dd HH:MM'));
save(fullfile(out, 'MR004_geometry.mat'), 'hpFront', 'hpRear', 'label');
writetable(C, fullfile(out, 'MR004_corner_combos.csv'));
% kinematic summary of the picked corners (what changed vs MR003)
km = cell(0, 3);
for nm = {best.f, best.r}
    d = sv.(nm{1}).d1; fn = fieldnames(d);
    for q = 1:numel(fn), if isnumeric(d.(fn{q})) && isscalar(d.(fn{q})), km(end + 1, :) = {nm{1}, fn{q}, d.(fn{q})}; end, end %#ok<SAGROW>
end
K = cell2table(km, 'VariableNames', {'corner', 'metric', 'value'}); disp(K); writetable(K, fullfile(out, 'MR004_corner_metrics.csv'));
% ---------------------------------------------------------------- 2. CAD export (geometry + stations)
car4 = carMR004(struct('frame', false));
Ly = load(fullfile(o3, 'MR003_layout.mat'));
hf = car4.geometry.hpFront; hr = car4.geometry.hpRear;
lr = car4.structure.compliance.linkTube_mm(1) / 2; dr = car4.setup.damper.envelope.bodyR_mm;
ob = struct('p1', {hf.pushrod.inboardOnArm, hf.bellcrank.pivot, hf.bellcrank.pivot, hf.bellcrank.damperArmPoint0}, ...
            'p2', {hf.bellcrank.pushrodArmPoint0, hf.bellcrank.pushrodArmPoint0, hf.bellcrank.damperArmPoint0, hf.damper.chassisPoint}, ...
            'r', {lr, lr, lr, dr});
RRu = checkFrameRules(Ly.S, struct('cockpitObstacles', ob)); disp(RRu.table(:, 1:6));
cr = checkRules(prep(car4)); disp(cr.table);
vf = fullfile(out, 'MR004_variables.txt');
X = exportFrameVariables(car4, Ly.S, Ly.B, vf); disp(X.tabs);
writetable(X.tabs(:, {'pickup', 'tube', 'tab_mm', 'pass_8_25'}), fullfile(out, 'MR004_tab_lengths.csv'));
writetable(RRu.table, fullfile(out, 'MR004_frame_rules.csv'));
% ---------------------------------------------------------------- 3. frame members on the exported frame
FM = frameMacroModel(vf);
fprintf('frame model: %d nodes, %d elements, %d members, snaps %d\n', size(FM.X, 1), size(FM.E, 1), height(FM.members), height(FM.snaps));
t0 = tic; R = optimizeFrameMembers(FM, car4, struct('debug', true)); fprintf('member optimiser %.0f s\n', toc(t0));
fprintf('frame: %s %.2f kg tubes (MR003 sizes on this topology %.2f), K_FE %.0f (%.0f), car K %.0f N m/deg, stuck: %s\n', R.family, R.mass_kg, R.baseline.mass_kg, ...
    R.K_NmPerDeg, R.baseline.K_NmPerDeg, R.Kcar_NmPerDeg, strjoin(R.stuck', ', '));
disp(R.skus); disp(R.braces); disp(R.mountFlags(R.mountFlags.needsBracket, :)); disp(R.notes');
% the edge alternative (report only): SF 1.25 on the recurring cases, 1.0 on the rare ones - what riding closer to welded
% yield would save, for the decision record (the design uses the reliability-first R above)
try
    R2 = optimizeFrameMembers(FM, car4, struct('SFstress', 1.25, 'SFdesign', 1.0, 'family', R.family));
    fprintf('EDGE alternative (SF 1.25 / 1.0): %.2f kg tubes, car K %.0f, points vs design %+.2f, stuck: %s\n', R2.mass_kg, R2.Kcar_NmPerDeg, R2.pointsDelta - R.pointsDelta, strjoin(R2.stuck', ', '));
catch err
    R2 = []; fprintf('edge alternative failed: %s\n', err.message);
end
% members over the allowable at the MR003 sizes, by load-case kind (where the mass goes)
B = R.baseline.members; ov = B.stressRatio > 1 & ~B.removed & ~strcmp(B.sku, 'NaNxNaN');
fprintf('MR003 sizes on this frame: %d members over the allowable (%d recurring-case, %d rare-case governed)\n', nnz(ov), nnz(ov & ~contains(B.governingCase, {'Bump', 'Curb'})), nnz(ov & contains(B.governingCase, {'Bump', 'Curb'})));
writetable(R.members, fullfile(out, 'MR004_tube_schedule.csv'));
writetable(R.skus, fullfile(out, 'MR004_tube_order.csv'));
if ~isempty(R.braces), writetable(R.braces(:, {'pair', 'loadPoint', 'host', 'toMember', 'length_mm', 'score'}), fullfile(out, 'MR004_mount_braces.csv')); end
writetable(R.mountFlags, fullfile(out, 'MR004_mount_flags.csv'));
% SES tube table: every rule-class member against its F.3.2.1 / FS T 3.2.1 minimum
Mm = R.members(~R.members.removed & ismember(R.members.ruleClass, {'A', 'B', 'C'}), :);
mins = containers.Map({'A', 'B', 'C'}, {[25 2.0 173 11320], [25 1.2 119 8509], [25 1.2 91 6695]});
ses = cell(height(Mm), 10);
for k = 1:height(Mm)
    m = mins(Mm.ruleClass{k}); D = Mm.od_mm(k); t = Mm.wall_mm(k); A = pi / 4 * (D^2 - (D - 2 * t)^2); I = pi / 64 * (D^4 - (D - 2 * t)^4);
    ses(k, :) = {Mm.member{k}, Mm.ruleClass{k}, Mm.sku{k}, D, t, A, I, m(3), m(4), D >= m(1) - 1e-9 && t >= m(2) - 1e-9 && A >= m(3) && I >= m(4)};
end
SES = cell2table(ses, 'VariableNames', {'member', 'class', 'sku', 'od_mm', 'wall_mm', 'A_mm2', 'I_mm4', 'Amin_mm2', 'Imin_mm4', 'pass'});
disp(SES); writetable(SES, fullfile(out, 'MR004_SES_tubes.csv'));
if ~all(SES.pass), warning('a rule-class member is below its minimum - check MR004_SES_tubes.csv'); end
% frame mass / stiffness back into the car: CAD frame row + (optimised tubes - MR003 sizes on the same topology)
frame = struct('dMass_kg', R.mass_kg - R.baseline.mass_kg, 'K_NmPerDeg', R.Kcar_NmPerDeg, 'tubeMass_kg', R.mass_kg, ...
    'label', sprintf('MR004 members (%s, %d SKUs, %d braces), %s', R.family, height(R.skus), height(R.braces) / 2, datestr(now, 'yyyy-mm-dd HH:MM')));
save(fullfile(out, 'MR004_frame.mat'), 'frame', 'R', 'R2');
car4 = carMR004();
p4 = fsP(prep(car4)); fprintf('MR004 with its frame: %.1f kg car, K %.0f N m/deg -> %.2f FS points (geometry pick %.2f)\n', car4.mass.total_kg, car4.chassis.torsionalStiffness_NmPerDeg, mean(p4), best.points);
% SKU + brace variables for the CAD macro (cad/MR004_build_car_E.bas): SKU<n>_OD / _WALL, SKU_<MEMBER> = n, BRACE<k>_A/B
appendCadVariables(vf, R);
% ---------------------------------------------------------------- 4. package tables
P4 = massProperties(car4); writetable(P4.table, fullfile(out, 'MR004_mass_table.csv'));
V = containers.Map(X.vars(:, 1), X.vars(:, 2)); g = @(n) [V([n '_X']) V([n '_Y']) V([n '_Z'])];
M = {}; tb = X.tabs;
for k = 1:height(tb), M(end + 1, :) = {tb.pickup{k}, tb.hardpoint(k, :), tb.tube{k}, sprintf('tab %.1f mm', tb.tab_mm(k))}; end %#ok<SAGROW>
for n = {'FBCP', 'RBCP'}, M(end + 1, :) = {[n{1} ' (rocker pivot)'], g(n{1}), 'see tab list', 'ranked actuation solve'}; end %#ok<SAGROW>
for n = {'FDCP', 'RDCP'}, M(end + 1, :) = {[n{1} ' (damper chassis eye)'], g(n{1}), 'see tab list', 'ranked actuation solve, Ohlins TTX25'}; end %#ok<SAGROW>
for n = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'}, M(end + 1, :) = {[n{1} ' (engine mount)'], g(n{1}), 'engine laterals', 'team CAD mounts moved with the engine block'}; end %#ok<SAGROW>
M(end + 1, :) = {'DIFF centre', [V('DIFF_X') V('DIFF_Y') V('DIFF_Z')], 'carrier structure -> rear-post nodes (base + engine lateral)', 'chain pull into nodes (OPT_DIFF_NODES)'};
MP = cell2table(M(:, [1 3 4]), 'VariableNames', {'mount', 'member', 'source'}); Pm = cell2mat(M(:, 2));
MP.X = Pm(:, 1); MP.Y = Pm(:, 2); MP.Z = Pm(:, 3); MP = MP(:, {'mount', 'X', 'Y', 'Z', 'member', 'source'});
writetable(MP, fullfile(out, 'MR004_mounting_points.csv'));
tf = endsWith(X.vars(:, 1), '_TFX'); tn = erase(X.vars(tf, 1), '_TFX');
Ptab = cell2mat(cellfun(@(n) [V([n '_TFX']) V([n '_TFY']) V([n '_TFZ'])], tn, 'UniformOutput', false));
Wf = weldabilityCheck(Ly.S, struct('tabs', Ptab, 'tabNames', {tn})); writetable(Wf, fullfile(out, 'MR004_weldability.csv'));
% packaging envelopes (fuel cell, radiator, electrics, exhaust) on the MR004 car
try
    [Pe, info] = packagingEnvelopes(Ly.S, car4, struct('massTable', P4.table));
    Te = table(Pe.name, Pe.size_mm, Pe.lo, Pe.hi, Pe.centre, Pe.shift_mm, Pe.region, Pe.note, 'VariableNames', {'name', 'size_mm', 'lo', 'hi', 'centre', 'shift_mm', 'region', 'basis'});
    writetable(Te, fullfile(out, 'MR004_envelopes.csv')); fprintf('envelopes: %d placed, free behind the firewall %.1f L\n', nnz(~any(isnan(Pe.lo), 2)), info.freeBehindFW_L);
    fid = fopen(vf, 'a');
    for i = 1:height(Pe)
        if any(isnan(Pe.lo(i, :))), continue, end
        nm = upper(regexprep(Pe.name{i}, '\W+', '_')); axn = 'XYZ';
        for a = 1:3, fprintf(fid, '"ENV_%s_%s0" = %.4f\n"ENV_%s_%s1" = %.4f\n', nm, axn(a), Pe.lo(i, a), nm, axn(a), Pe.hi(i, a)); end
    end
    fclose(fid);
catch err
    fprintf('envelopes failed: %s\n', err.message);
end
save(fullfile(out, 'stage3_export.mat'), 'X', 'RRu', 'cr', 'MP', 'best', 'hpFront', 'hpRear', 'R', 'SES', 'p4', 'C');
fprintf('CAD EXPORT DONE %s\n', datestr(now));
if ~isempty(getenv('MR004_EXPORT_ONLY')), return, end
% ---------------------------------------------------------------- 5. benchmark, compliance, aero balance, 7-DOF
car3 = carMR003();
[p3, T3] = fsP(prep(car3)); [p4b, T4] = fsP(prep(car4));
fprintf('FS points (full aero, identical assumptions): MR003 v3 %.2f %s | MR004 %.2f %s\n', mean(p3), mat2str(T3, 5), mean(p4b), mat2str(T4, 5));
cd4 = car4; cd4.structure.compliance.model = 'derived'; pc = mean(fsP(rigLimKeepCompliance(cd4)));
fprintf('MR004 with derived link compliance: %.2f pts\n', pc);
cf4 = aeroConfig(prep(car4), 'full'); r4 = runEvent(cf4, 'Endurance', struct('progress', @(f, m) [])); s4 = r4.res;
corr4 = abs(s4.lat_g) > 0.5 * max(abs(s4.lat_g)); vs = sort(s4.V(corr4)); Vst = [vs(ceil(0.9 * numel(vs))), vs(end)];
[copT, copInfo] = optimizeCoP(cf4, @(c) mr003FsDirect(c, 'full', ctx, Vc, Tmin, c.aero.CoP_front_frac), Vst);
fprintf('aero balance target: CoP front share %.3f (static front %.3f) at %s m/s\n', copT, copInfo.ff, mat2str(Vst, 3)); disp(copInfo.history);
writetable(copInfo.history, fullfile(out, 'MR004_cop_scan.csv'));
tr = NaN;
try
    t0 = tic; cf = bestArbMMM(aeroConfig(prep(car4), 'full')); o = runEvent(cf, 'Autocross', struct('model', 'transient', 'progress', @(f, m) []));
    tr = o.res.lap_time; fprintf('7-DOF autocross MR004: %.3f s (%.0f s wall)\n', tr, toc(t0));
catch err
    fprintf('7-DOF autocross failed: %s\n', err.message);
end
save(fullfile(out, 'stage3.mat'), 'p3', 'T3', 'p4b', 'T4', 'pc', 'copT', 'copInfo', 'tr', 'R', 'best', 'C');
fprintf('STAGE3 DONE %s\n', datestr(now));

% =====================================================================================================================
function c = rigLim(c)
c.structure.compliance.model = 'rigid'; c = rigLimKeepCompliance(c);
end
function c = rigLimKeepCompliance(c)
c.powertrain.engine.redline_rpm = 14400;
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
function c = setGeo(c, hf, hr)
c.geometry.hpFront = hf; c.geometry.hpRear = hr;
c.geometry.wheelbaseBallJoint_mm = hr.lower.ballJoint0(1) - hf.lower.ballJoint0(1);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
function appendCadVariables(vf, R)
% tube sizes and mount braces for the MR004 macro: SKU<n>_OD / SKU<n>_WALL (n = 1..N_SKU, light -> heavy), SKU_<MEMBER> = n
% (member = the frame-model pair name in upper case, non-alphanumerics -> _), BRACE<k>_AX..BZ (left side, mirrored by the
% macro) with BRACE<k>_SKU
Mt = R.members(~R.members.removed & ~strcmp(R.members.sku, 'engine'), :);
[u, ~, iu] = unique(Mt.sku, 'stable'); odu = accumarray(iu, Mt.od_mm, [], @max); wu = accumarray(iu, Mt.wall_mm, [], @max);
[~, o] = sort(odu .^ 2 - (odu - 2 * wu) .^ 2); rank = zeros(numel(u), 1); rank(o) = 1:numel(u);
fid = fopen(vf, 'a');
fprintf(fid, '"N_SKU" = %d\n', numel(u));
for k = 1:numel(u), fprintf(fid, '"SKU%d_OD" = %.4f\n"SKU%d_WALL" = %.4f\n', rank(k), odu(k), rank(k), wu(k)); end
key = @(s) upper(regexprep(regexprep(s, '_[LR]$', ''), '\W+', '_'));
done = {};
for k = 1:height(Mt)
    kk = key(Mt.member{k}); if any(strcmp(done, kk)), continue, end
    done{end + 1} = kk; fprintf(fid, '"SKU_%s" = %d\n', kk, rank(iu(k))); %#ok<AGROW>
end
% members the optimiser removed: SKU 0 (the macro draws nothing for them); class defaults for anything not listed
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
fprintf(fid, '"N_BRACE" = %d\n', nb);
fclose(fid);
end
