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
% env MR004_FRONTS = 'tray' keeps only the front solves whose name contains it (pass 2), '-tray' drops them (v1)
ff = getenv('MR004_FRONTS');
if ~isempty(ff), if ff(1) == '-', fronts = fronts(~contains(fronts, ff(2:end))); else, fronts = fronts(contains(fronts, ff)); end, end
% env MR004_REQUIRE_NC = 1 (v2): only the actuation re-solves that passed the frame-tube clearance (+ node window) check,
% tests/dev/dev_mr004_stage2b_nodes.m - suffix N (window + clearance) or C (clearance only)
if ~isempty(getenv('MR004_REQUIRE_NC')), fronts = fronts(endsWith(fronts, {'N', 'C'})); rears = rears(endsWith(rears, {'N', 'C'})); end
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
% drivability gate before points (toe is invisible to the QSS lap sim): bump steer <= 0.10 deg RMS over +-25 mm at both axles
bsF = cellfun(@(n) sv.(n).d1.bumpSteer, C.front); bsR = cellfun(@(n) sv.(n).d1.bumpSteer, C.rear);
C.bumpSteerF = bsF; C.bumpSteerR = bsR;
F = C(C.feasible & bsF <= 0.10 & bsR <= 0.10, :);
if isempty(F), F = C(C.feasible, :); warning('no combination under 0.10 deg bump steer - taking the feasible ones'); end
if isempty(F), F = C; warning('no feasible combination - taking the best infeasible one'); end
near = F(F.points >= max(F.points) * (1 - 0.005), :); [~, ib] = min(near.maxToeLinkRatio);
best = struct('f', near.front{ib}, 'r', near.rear{ib}, 'points', near.points(ib));
fprintf('PICK (load first): %s + %s, %.2f pts (best %.2f)\n', best.f, best.r, best.points, max(F.points));
% env MR004_FRAMEPICK = 1 (v2): the frame in the loop - the geometry points cannot see the frame mass the corner's loads set
% (node windows, transmission angles), so the top combinations (within 1.5 pts) each get their frame optimised (imperial,
% fatigue + kerb loads of the first one) and are re-scored with it; the best total wins
if ~isempty(getenv('MR004_FRAMEPICK'))
    G = sortrows(F(F.points >= max(F.points) - 1.5, :), 'points', 'descend'); G = G(1:min(4, height(G)), :); G.framePts = nan(height(G), 1); G.tube_kg = G.framePts;
    for q = 1:height(G)
        try
            vq = ''; if isfield(sv.(G.front{q}), 'vr'), vq = sv.(G.front{q}).vr; end
            cq = setGeo(carMR004(struct('geometry', false, 'frame', false, 'variant', vq)), sv.(G.front{q}).hp, sv.(G.rear{q}).hp);
            lq = 'MR003_layout.mat'; if strcmp(vq, 'tray'), lq = 'MR004tray_layout.mat'; end
            Lq = load(fullfile(o3, lq)); vfq = fullfile(tempdir, sprintf('mr004_pick_%d.txt', q)); exportFrameVariables(cq, Lq.S, Lq.B, vfq); FMq = frameMacroModel(vfq);
            if q == 1, cq = withKerbFactors(cq); KF = cq.structure; FSq = frameFatigueSpectrum(cq, FMq, struct('designLife_km', 1100)); else, cq.structure = KF; end
            secQ = repmat([25.4 1.2446], height(FMq.members), 1); cq.chassis.torsionalStiffness_NmPerDeg = frameFE(FMq, secQ, struct('name', {}, 'F', {}, 'kind', {})).K_NmPerDeg;
            FSq.LCunit = frameLoadCasesFE(cq, FMq, struct('unit', true));     % this corner's own unit cases on its own frame
            Rq = optimizeFrameMembers(FMq, cq, struct('family', 'imperial', 'fatigue', FSq, 'Kscale', 1, 'pointsPerKg', 1.3));
            iq = find(contains({cq.mass.components.name}, 'Chassis frame'), 1);
            cq.mass.components(iq).mass_kg = cq.mass.components(iq).mass_kg + Rq.mass_kg - Rq.baseline.mass_kg; cq.chassis.torsionalStiffness_NmPerDeg = Rq.Kcar_NmPerDeg;
            cq = carRederiveTotals(cq); G.framePts(q) = mean(fsP(prep(cq))); G.tube_kg(q) = Rq.mass_kg;
            fprintf('frame pick %s + %s: geometry %.2f, with its frame %.2f pts (%.2f kg tubes, stuck %d)\n', G.front{q}, G.rear{q}, G.points(q), G.framePts(q), Rq.mass_kg, numel(Rq.stuck));
        catch err
            fprintf('frame pick %s + %s failed: %s\n', G.front{q}, G.rear{q}, err.message);
        end
    end
    disp(G); writetable(G, fullfile(out, 'MR004_frame_pick.csv'));
    if any(isfinite(G.framePts)), [~, iq] = max(G.framePts); best = struct('f', G.front{iq}, 'r', G.rear{iq}, 'points', G.points(iq)); fprintf('PICK (frame in the loop): %s + %s\n', best.f, best.r); end
end
hpFront = sv.(best.f).hp; hpRear = sv.(best.r).hp; label = sprintf('MR004 designed geometry (%s + %s), %s', best.f, best.r, datestr(now, 'yyyy-mm-dd HH:MM'));
variant = ''; if isfield(sv.(best.f), 'vr'), variant = sv.(best.f).vr; end
save(fullfile(out, 'MR004_geometry.mat'), 'hpFront', 'hpRear', 'label', 'variant');
writetable(C, fullfile(out, 'MR004_corner_combos.csv'));
% kinematic summary of the picked corners (what changed vs MR003)
km = cell(0, 3);
for nm = {best.f, best.r}
    d = sv.(nm{1}).d1; fn = fieldnames(d);
    for q = 1:numel(fn), if isnumeric(d.(fn{q})) && isscalar(d.(fn{q})), km(end + 1, :) = {nm{1}, fn{q}, d.(fn{q})}; end, end %#ok<SAGROW>
end
K = cell2table(km, 'VariableNames', {'corner', 'metric', 'value'}); disp(K); writetable(K, fullfile(out, 'MR004_corner_metrics.csv'));
% ---------------------------------------------------------------- 2. CAD export (geometry + stations)
vrPick = ''; if isfield(sv.(best.f), 'vr'), vrPick = sv.(best.f).vr; end
c4o = struct('frame', false, 'variant', vrPick); car4 = carMR004(c4o);
layF = 'MR003_layout.mat'; if strcmp(vrPick, 'tray'), layF = 'MR004tray_layout.mat'; end
Ly = load(fullfile(o3, layF)); fprintf('export with variant ''%s'' on %s\n', vrPick, layF);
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
% the FE's load feet must be the CAD's tab feet (4 Nov 2026 review: FUFAI sat 66 mm off its CAD foot in the provisional run)
bad = FM.footCheck(FM.footCheck.cadFootToTube_mm > 1, :);
if ~isempty(bad), disp(bad); warning('MR004:footMismatch', '%d CAD tab feet are not on a frame tube - the FE and the CAD disagree', height(bad)); end
% exchange rates at THIS car (4 Nov 2026 review): the optimiser's default 0.85 pt/kg is the MR003 surrogate's; direct scoring
% at MR004 gives ~1.3 - finite differences on the direct scorer (+5 kg on the frame row, +1000 N m/deg)
% the frame's own stiffness (4 Nov 2026 review): car K = the free-free FE K of the optimised frame (Kscale 1); the old 2.3x
% scale to MR002E's 2302 N m/deg had no traceable test behind it - a torsion test of the built frame should replace both.
% Rates are taken at the FE stiffness of this topology at the MR003 sizes, where the car will actually sit.
secU = repmat([25.4 1.2446], height(FM.members), 1); kFE0 = frameFE(FM, secU, struct('name', {}, 'F', {}, 'kind', {})).K_NmPerDeg;
car4.chassis.torsionalStiffness_NmPerDeg = kFE0; fprintf('FE free-free K of this topology at 1.000 x 0.049 everywhere: %.0f N m/deg\n', kFE0);
pts0 = mean(fsP(prep(car4)));
cM = car4; i0 = find(contains({cM.mass.components.name}, 'Chassis frame'), 1);
cM.mass.components(i0).mass_kg = cM.mass.components(i0).mass_kg + 5; cM = carRederiveTotals(cM);
cKp = car4; cKp.chassis.torsionalStiffness_NmPerDeg = cKp.chassis.torsionalStiffness_NmPerDeg + 1000;
ppk = (pts0 - mean(fsP(prep(cM)))) / 5; ppK = (mean(fsP(prep(cKp))) - pts0) / 1000;
fprintf('exchange rates at this car: %.3f pt/kg, %.4f pt per 100 N m/deg (base %.2f pts)\n', ppk, 100 * ppK, pts0);
% rare vertical / curb cases from the SimSuite (structure/kerbStrikeLoads.m: 36-state transient over a 50 mm kerb at the
% lap's 95th-percentile speed; lateral capped at the corner's weakest link) - replaces the 3 g / 3 g + 2 g placeholders
car4 = withKerbFactors(car4);
% fatigue on the lap spectrum (structure/frameFatigueSpectrum.m): one season (team decision, 4 Nov 2026)
t0 = tic; FS = frameFatigueSpectrum(car4, FM, struct('designLife_km', 1100));
fprintf('fatigue spectrum: %d samples over %d laps (%.0f m), %.0f laps of life, %s: dsC %g MPa m %g gammaMf %.2f (%.0f s)\n', size(FS.C, 1), FS.lapsInHistory, ...
    FS.lapLength_m, FS.nLapsLife, FS.detail, FS.FAT, FS.m, FS.gammaMf, toc(t0));
ro = struct('debug', true, 'pointsPerKg', max(ppk, 0), 'pointsPerNmPerDeg', max(ppK, 0), 'fatigue', FS, 'Kscale', 1);
t0 = tic; R = optimizeFrameMembers(FM, car4, ro); fprintf('member optimiser %.0f s\n', toc(t0));
fprintf('frame: %s %.2f kg tubes (MR003 sizes on this topology %.2f), K_FE %.0f (%.0f), car K %.0f N m/deg, stuck: %s\n', R.family, R.mass_kg, R.baseline.mass_kg, ...
    R.K_NmPerDeg, R.baseline.K_NmPerDeg, R.Kcar_NmPerDeg, strjoin(R.stuck', ', '));
disp(R.skus); disp(R.braces); disp(R.mountFlags(R.mountFlags.needsBracket, :)); disp(R.notes');
% the edge alternative (report only): no yield margin at limit load (SF 1.0) and no partial factor on the fatigue strength -
% what riding the edge would save, for the decision record (the design uses the reliability-first R above)
try
    FS2 = FS; FS2.gammaMf = 1.0;   % edge: no fitting factor at limit load, no partial factor on the fatigue strength
    R2 = optimizeFrameMembers(FM, car4, struct('SFstress', 1.0, 'SFdesign', 1.0, 'family', R.family, 'pointsPerKg', ro.pointsPerKg, ...
        'pointsPerNmPerDeg', ro.pointsPerNmPerDeg, 'fatigue', FS2, 'Kscale', 1));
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
% FEA brief: the 15 most-utilised beam elements (nominal von Mises / allowable of their case kind) - where a SolidWorks
% Simulation run of the weldment (tabs and gussets modelled) should look first before the tube order is placed
ER = R.elementRatios; rm = max([ER.static, ER.buckling, ER.fatigue], [], 2); [~, o] = sort(rm, 'descend'); o = o(1:min(15, numel(o)));
Xn = R.FM.X; En = R.FM.E; elName = R.FM.members.name(R.FM.elMember);
kind = repmat({'static'}, numel(o), 1); kind(ER.buckling(o) >= max(ER.static(o), ER.fatigue(o))) = {'buckling'}; kind(ER.fatigue(o) >= max(ER.static(o), ER.buckling(o))) = {'fatigue'};
HS = table(elName(o), round(Xn(En(o, 1), :)), round(Xn(En(o, 2), :)), round(ER.static(o), 2), round(ER.buckling(o), 2), round(ER.fatigue(o), 2), kind, ER.staticCase(o), ...
    'VariableNames', {'member', 'nodeA_mm', 'nodeB_mm', 'staticRatio', 'bucklingRatio', 'fatigueRatio', 'governs', 'staticCase'});
disp(HS); writetable(HS, fullfile(out, 'MR004_FEA_hotspots.csv'));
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
% the Design page lists reports/<NAME>/ folders with a <NAME>_layout.mat (S, B, car): MR004 runs on MR003 v3's stations
S = Ly.S; B = Ly.B; car = car4; Rlay = getfield_or(Ly, 'R', []); save(fullfile(out, 'MR004_layout.mat'), 'S', 'B', 'car', 'Rlay');
car4 = carMR004(struct('variant', vrPick));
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
fprintf('FS points (full aero): MR003 v3 as built in its package %.2f %s | MR004 %.2f %s\n', mean(p3), mat2str(T3, 5), mean(p4b), mat2str(T4, 5));
% LIKE FOR LIKE: MR003 v3 under the MR004 assumptions - the built-up unsprung model and its OWN frame sized by the same
% member optimiser (same loads, same reliability criterion) - so the MR004 gain is the design, not the modelling
try
    car3u = applyUnsprungModel(carMR003());
    FM3 = frameMacroModel(fullfile(o3, 'MR003_variables.txt'));
    car3u = withKerbFactors(car3u); FS3 = frameFatigueSpectrum(car3u, FM3, struct('designLife_km', 1100));
    R3 = optimizeFrameMembers(FM3, car3u, struct('family', R.family, 'pointsPerKg', ro.pointsPerKg, 'pointsPerNmPerDeg', ro.pointsPerNmPerDeg, 'fatigue', FS3, 'Kscale', 1));
    i3 = find(contains({car3u.mass.components.name}, 'Chassis frame'), 1);
    car3u.mass.components(i3).mass_kg = car3u.mass.components(i3).mass_kg + R3.mass_kg - R3.baseline.mass_kg;
    car3u.chassis.torsionalStiffness_NmPerDeg = R3.Kcar_NmPerDeg; car3u = carRederiveTotals(car3u);
    p3u = fsP(prep(car3u));
    fprintf('LIKE FOR LIKE (unsprung model + own optimised frame): MR003 v3 %.2f (%.1f kg, frame %.2f kg tubes, stuck: %s) | MR004 %.2f (%.1f kg, frame %.2f kg) -> MR004 %+.2f\n', ...
        mean(p3u), car3u.mass.total_kg, R3.mass_kg, strjoin(R3.stuck', ', '), mean(p4b), car4.mass.total_kg, R.mass_kg, mean(p4b) - mean(p3u));
catch err
    p3u = NaN; R3 = []; fprintf('like-for-like MR003 failed: %s\n', err.message);
end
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
if isfinite(tr), fprintf('transient vs QSS autocross: %.3f vs %.3f s (%+.1f %%)\n', tr, T4(3), 100 * (tr / T4(3) - 1)); end
% the Design page (app/FSAE_SimSuite.m, Points tab) reads <NAME>_benchmark.csv and stage1j.mat (Tmin, T3 = this car's times)
VB = table([mean(p3); mean(p3u); mean(p4b)], [mean(p3); mean(p3u); mean(p4b)], 'VariableNames', {'full', 'mean'}, ...
    'RowNames', {'MR003 v3 (as built, its package assumptions)', 'MR003 v3 like-for-like (unsprung model + own optimised frame)', 'MR004'});
writetable(VB, fullfile(out, 'MR004_benchmark.csv'), 'WriteRowNames', true);
T3s = T3; T3 = T4; save(fullfile(out, 'stage1j.mat'), 'Tmin', 'T3'); T3 = T3s;   %#ok<NASGU> (T3 here = MR004's own times for the app)
save(fullfile(out, 'stage3.mat'), 'p3', 'T3', 'p4b', 'T4', 'p3u', 'R3', 'pc', 'copT', 'copInfo', 'tr', 'R', 'best', 'C');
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

function car = withKerbFactors(car)
% the rare design cases from the car's own transient (structure/kerbStrikeLoads.m)
t0 = tic; KS = kerbStrikeLoads(car);
st = getfield_or(car, 'structure', structureDefaults()); d0 = structureDefaults();
if ~isfield(st, 'loadFactors'), st.loadFactors = d0.loadFactors; end
% curb lateral: the lateral force the struck tyre already carries cornering at the limit (the GGV peak ay, per wheel by
% its static load) - it cannot build further inside the ~10 ms spike (relaxation length) - capped by the weakest link
lc = min([KS.ayMax_g, KS.curbLateralCap_g(isfinite(KS.curbLateralCap_g))]);
st.loadFactors.bumpG = KS.factor; st.loadFactors.curbVerticalG = KS.factor; st.loadFactors.curbLateralG = lc;
car.structure = st;
fprintf('kerb strike %.0f mm x %.1f m at %.1f m/s (cornering V95): tyre-equivalent vertical factor F %.2f / R %.2f (placeholder 3.0), min tyre Fz %s N, curb lateral = GGV ay %.2f g, link cap %s g -> %.2f g (placeholder 2.0) (%.0f s)\n', ...
    1000 * KS.height_m, KS.length_m, KS.V_mps, KS.factor, mat2str(round(KS.minTyreFz_N)), KS.ayMax_g, mat2str(KS.curbLateralCap_g, 3), lc, toc(t0));
end
