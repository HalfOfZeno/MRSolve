% dev_mr003_stage3 (2 Nov 2026): MR003 STEP 3 - pick the corner solves, benchmark against MR001 / MR002 / MR002E
% under IDENTICAL assumptions, compliance + load + 7-DOF checks, export the CAD package to reports/MR003/.
% Identical assumptions for every car: CAD-informed masses (MR002E rows; MR003 its own station layout), rigid links,
% ideal slip, rev limiter 14,400 rpm (end of the dyno curve), K = MR002E 2302 N m/deg (MR003: FE-scaled), the same
% bench, all three aero configs (full: CoP = static front fraction).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 3 start %s\n', datestr(now));
L = load(fullfile(out, 'stage1i_surface.mat')); ctx = L.ctx; Vc = L.Vc; J = load(fullfile(out, 'stage1j.mat'), 'Tmin');
Tmin = J.Tmin; cfg = {'full'};   % FS Alpe Adria objective (user 3 Nov): FS 2027 D 9.1.1, full aero, Tmin from FSG26 results
fsP = @(c) mr003FsDirect(c, 'full', ctx, Vc, Tmin);   % every car at its own best ARB (bestArbMMM)
lim = @limiter;
prep = @(c) rig(lim(c));
% --- 1. corner solves -> best combination -------------------------------------
car0 = carMR003(struct('geometry', false));
sv = struct();
for ax = {'front', 'rear'}
    for sd = {'generic', 'car'}
        f = fullfile(out, sprintf('solve_%s_%s.mat', ax{1}, sd{1}));
        if isfile(f), sv.([ax{1} '_' sd{1}]) = load(f); fprintf('%s %s: feasible %d gMax %.3f toeLink %.2f N/N\n', ax{1}, sd{1}, sv.([ax{1} '_' sd{1}]).RR.feasible, sv.([ax{1} '_' sd{1}]).RR.gMax, sv.([ax{1} '_' sd{1}]).d1.toeLinkRatio); end
    end
end
fF = fieldnames(sv); fronts = fF(startsWith(fF, 'front')); rears = fF(startsWith(fF, 'rear'));
% env MR003_PICK = 'front_generic+rear_generic' re-exports one known pick (4 Nov: actuation-only re-solve, wishbones held);
% env MR003_EXPORT_ONLY = 1 stops after the CAD export
pk = getenv('MR003_PICK'); if ~isempty(pk), pk = strsplit(pk, '+'); fronts = pk(1); rears = pk(2); fprintf('forced pick %s + %s\n', pk{:}); end
best = struct('p', -inf); cmb = cell(0, 5);
for i = 1:numel(fronts)
    for j = 1:numel(rears)
        c = car0; c.geometry.hpFront = sv.(fronts{i}).hp; c.geometry.hpRear = sv.(rears{j}).hp;
        c.geometry.wheelbaseBallJoint_mm = c.geometry.hpRear.lower.ballJoint0(1) - c.geometry.hpFront.lower.ballJoint0(1);
        p = fsP(prep(c));
        ok = sv.(fronts{i}).RR.feasible && sv.(rears{j}).RR.feasible;
        fprintf('combo %-14s + %-12s feasible %d points %s mean %.2f\n', fronts{i}, rears{j}, ok, mat2str(p, 5), mean(p));
        cmb(end+1, :) = {fronts{i}, rears{j}, ok, mean(p), max(sv.(fronts{i}).d1.toeLinkRatio, sv.(rears{j}).d1.toeLinkRatio)}; %#ok<AGROW>
    end
end
% LOAD-FIRST pick (user 3 Nov): among the feasible combinations within 0.5 % of the best FS points (below what this model
% can be trusted to separate, see the confidence notes), take the one with the lowest steering / toe-link load per unit
% tyre Fy - lighter links and rod ends, less toe compliance, better odds of finishing Endurance. MR002E handoff 6.5.
C = cell2table(cmb, 'VariableNames', {'front', 'rear', 'feasible', 'points', 'maxToeLinkRatio'}); disp(C);
F = C(C.feasible, :); near = F(F.points >= max(F.points) * (1 - 0.005), :); [~, ib] = min(near.maxToeLinkRatio);
best = struct('p', near.points(ib), 'f', near.front{ib}, 'r', near.rear{ib}, 'pts', near.points(ib));
fprintf('PICK (load first): %s + %s, %.2f pts (best %.2f), max toe-link %.2f N/N\n', best.f, best.r, best.p, max(F.points), near.maxToeLinkRatio(ib));
hpFront = sv.(best.f).hp; hpRear = sv.(best.r).hp; label = sprintf('MR003 designed geometry (%s + %s), %s', best.f, best.r, datestr(now, 'yyyy-mm-dd HH:MM'));
save(fullfile(out, 'MR003_geometry.mat'), 'hpFront', 'hpRear', 'label');
car3 = carMR003();
% --- CAD PACKAGE FIRST (user 3 Nov: CAD is the priority): rules + export right after the geometry pick --- -------------------------------------------------------
Ly = load(fullfile(out, 'MR003_layout.mat'));
hf = car3.geometry.hpFront; st = car3.structure;
lr = st.compliance.linkTube_mm(1) / 2; dr = getfield_or(getfield_or(car3.setup.damper, 'envelope', struct()), 'bodyR_mm', 24.6);
ob = struct('p1', {hf.pushrod.inboardOnArm, hf.bellcrank.pivot, hf.bellcrank.pivot, hf.bellcrank.damperArmPoint0}, ...
            'p2', {hf.bellcrank.pushrodArmPoint0, hf.bellcrank.pushrodArmPoint0, hf.bellcrank.damperArmPoint0, hf.damper.chassisPoint}, ...
            'r', {lr, lr, lr, dr});                 % front pushrod, rocker arms (link-tube radius until the rocker is drawn), TTX25 body
RR = checkFrameRules(Ly.S, struct('cockpitObstacles', ob)); disp(RR.table(:, 1:6));
cr = checkRules(lim(car3)); disp(cr.table);
X = exportFrameVariables(car3, Ly.S, Ly.B, fullfile(out, 'MR003_variables.txt'));
disp(X.tabs);
writetable(X.tabs(:, {'pickup', 'tube', 'tab_mm', 'pass_8_25'}), fullfile(out, 'MR003_tab_lengths.csv'));
writetable(RR.table, fullfile(out, 'MR003_frame_rules.csv'));
P3 = massProperties(car3); writetable(P3.table, fullfile(out, 'MR003_mass_table.csv'));
% --- mounting-point list for the CAD agent (one row per mount, left side; right side mirrors except engine/diff) ---
V = containers.Map(X.vars(:, 1), X.vars(:, 2)); g = @(n) [V([n '_X']) V([n '_Y']) V([n '_Z'])];
M = {};
tb = X.tabs;
for k = 1:height(tb), M(end+1, :) = {tb.pickup{k}, tb.hardpoint(k, :), tb.tube{k}, sprintf('suspension pickup, tab %.1f mm', tb.tab_mm(k))}; end %#ok<SAGROW>
for n = {'FBCP', 'RBCP'}, M(end+1, :) = {[n{1} ' (rocker pivot)'], g(n{1}), 'FBHS / rear structure', 'ranked actuation solve'}; end %#ok<SAGROW>
for n = {'FDCP', 'RDCP'}, M(end+1, :) = {[n{1} ' (damper chassis eye)'], g(n{1}), 'FBHS / rear structure', 'ranked actuation solve, Ohlins TTX25 length'}; end %#ok<SAGROW>
M(end+1, :) = {'TRI (rack end / tie-rod inner)', g('TRI'), 'rack lateral', 'front ranked solve'};
for n = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'}, M(end+1, :) = {[n{1} ' (engine mount)'], g(n{1}), 'engine laterals', 'team CAD (MR002E) mounts moved with the engine block'}; end %#ok<SAGROW>
M(end+1, :) = {'DIFF centre', [V('DIFF_X') V('DIFF_Y') V('DIFF_Z')], 'diff carriers on the rear post', 'stage 1 (diff X), team CAD (Y, Z)'};
% Drexler DVT-DIFF-A-1 STEP (curve export): carrier faces at part X +-35, bolt circle R44, holes R4 (D8, M8 clearance).
% The STEP carries one hole instance per face (part (-35, 44, 0) and (+35, 38.11, 22) = R44 at 0 / 30 deg); the hole COUNT
% is a pattern feature not in the curve export - read it from the native diff model. Part -> car: X = DIFF_X + part Y,
% Y = 25.6 + part X, Z = DIFF_Z + part Z (chassis/partGeometry.m).
dX = V('DIFF_X'); dZ = V('DIFF_Z');
M(end+1, :) = {'DIFF carrier hole, sprocket side (ref. instance)', [dX + 44, 25.6 - 35, dZ], 'diff carrier plate (Y face)', 'Drexler STEP: D8 on R44, face Y = -9.4; count from native model'};
M(end+1, :) = {'DIFF carrier hole, far side (ref. instance)', [dX + 38.11, 25.6 + 35, dZ + 22], 'diff carrier plate (Y face)', 'Drexler STEP: D8 on R44, face Y = +60.6, 30 deg from the other face; count from native model'};
% Narrco 15T-11.4 rack: housing collars R11.25 (D22.5) at part X -116.1 / +124.6; with the clevis bolts (-140.5 / +149.0)
% centred on car Y 0, part X -> car Y = part X - 4.25, so the clamp stations sit at car Y -/+120.35 on the rack axis (TRI line).
tri = g('TRI');
for sY = [1 -1], M(end+1, :) = {sprintf('Rack housing clamp (Y %+.2f)', sY * 120.35), [tri(1), sY * 120.35, tri(3)], 'rack clamp to FBHS / front lower lateral', 'Narrco STEP collar R11.25 (D22.5), on the rack axis'}; end %#ok<SAGROW>
M(end+1, :) = {'Engine sprocket', [V('SPR_X') V('SPR_Y') V('SPR_Z')], '-', 'engine block'};
M(end+1, :) = {'Shoulder-harness bar (centre, side)', [Ly.S.harness(1) Ly.S.mh.y Ly.S.harness(2)], 'Main Hoop', 'T.2.6.1 + engine clearance'};
for z = [830 1020], M(end+1, :) = {sprintf('Head-restraint bar Z %d', z), [Ly.S.mh.x + (z - 82.7) * tand(Ly.S.mh.lean), 0, z], 'Main Hoop', 'T.2.8.5 (team CAD HR_Z)'}; end %#ok<SAGROW>
MP = cell2table(M(:, [1 3 4]), 'VariableNames', {'mount', 'member', 'source'}); P = cell2mat(M(:, 2));
MP.X = P(:, 1); MP.Y = P(:, 2); MP.Z = P(:, 3); MP = MP(:, {'mount', 'X', 'Y', 'Z', 'member', 'source'});
writetable(MP, fullfile(out, 'MR003_mounting_points.csv')); disp(MP);
% weldability flags (report only, user 3 Nov): node angles, tubes per node, bend radii, tabs near crowded nodes
tf = startsWith(X.vars(:, 1), '') & endsWith(X.vars(:, 1), '_TFX'); tn = erase(X.vars(tf, 1), '_TFX');
Ptab = cell2mat(cellfun(@(n) [V([n '_TFX']) V([n '_TFY']) V([n '_TFZ'])], tn, 'UniformOutput', false));
Wf = weldabilityCheck(Ly.S, struct('tabs', Ptab, 'tabNames', {tn})); disp(Wf); writetable(Wf, fullfile(out, 'MR003_weldability.csv'));
save(fullfile(out, 'stage3_export.mat'), 'X', 'RR', 'cr', 'MP', 'best', 'hpFront', 'hpRear'); fprintf('CAD EXPORT DONE %s\n', datestr(now));
if ~isempty(getenv('MR003_EXPORT_ONLY')), return, end
% --- 2. benchmark -------------------------------------------------------------
ref = carMR002Eref();
geo = @(name) loadGeo(name);
[g1f, g1r] = geo('MR001'); [g2f, g2r] = geo('MR002');
mk = @(hf, hr) setGeo(ref, hf, hr);
cars = {mk(g1f, g1r), mk(g2f, g2r), ref, mk(hpFront, translateX(hpRear, ref.geometry.wheelbase_m * 1000 - car3.geometry.wheelbase_m * 1000)), car3};
labels = {'MR001 geom (CAD mass)', 'MR002 geom (CAD mass)', 'MR002E', 'MR003 geom on MR002E layout', 'MR003'};
val = nan(numel(cars), numel(cfg)); T = cell(numel(cars), numel(cfg)); AR = cell(numel(cars), 1);
for i = 1:numel(cars)
    [val(i, :), T{i, 1}, AR{i}] = fsP(prep(cars{i}));   % own best ARB (bestArbMMM)
    fprintf('  %s best ARB F/R %s\n', labels{i}, mat2str(round(AR{i})));
    fprintf('%-30s points %s mean %.2f | FS 2027, full aero [acc skid ax endLap] %s\n', labels{i}, mat2str(val(i, :), 5), mean(val(i, :)), mat2str(T{i, 1}, 5));
end
VB = array2table([val mean(val, 2)], 'VariableNames', [cfg {'mean'}], 'RowNames', labels); disp(VB);
writetable(VB, fullfile(out, 'MR003_benchmark.csv'), 'WriteRowNames', true);
% --- 3. compliance check (derived links) -------------------------------------
cd3 = car3; cd3.structure.compliance.model = 'derived'; cdE = ref; cdE.structure.compliance.model = 'derived';
q1 = fsP(lim(cdE)); q2 = fsP(lim(cd3)); pc = [q1 q2];
fprintf('derived compliance, full aero: MR002E %.2f  MR003 %.2f pts\n', pc);
% --- 4. loads per kN of tyre force ------------------------------------------
Ld = struct();
for ax = {'front', 'rear'}
    hp = car3.geometry.(['hp' upper(ax{1}(1)) ax{1}(2:end)]); rp = rankedParams(car3, ax{1}); c = hpToCorner(hp, rp, ax{1}); [d1] = evaluateCornerR(c, rp);
    Ld.(ax{1}).toeLinkRatio = d1.toeLinkRatio; Ld.(ax{1}).metrics = d1;
    fprintf('%s: toe/tie link %.2f N per N of Fy\n', ax{1}, d1.toeLinkRatio);
end
% --- 5. 7-DOF transient autocross (finalists) ---------------------------------
tr = nan(1, 2); fin = {ref, car3};
for i = 1:2
    try
        t0 = tic; cf = bestArbMMM(aeroConfig(prep(fin{i}), 'full')); o = runEvent(cf, 'Autocross', struct('model', 'transient', 'progress', @(f, m) [])); tr(i) = o.res.lap_time;
        fprintf('7-DOF autocross %s: %.3f s (%.0f s wall)\n', ternary(i == 1, 'MR002E', 'MR003'), tr(i), toc(t0));
    catch ME
        fprintf('7-DOF autocross failed: %s\n', ME.message);
    end
end

% --- aero balance target (user 3 Nov): CoP front share maximising FS points with the limit yaw-stable ------------------
% stability speeds: the fastest cornering speeds of MR003's endurance lap (|lat g| > half its max), max and 90th percentile
cf3 = aeroConfig(prep(car3), 'full'); r3 = runEvent(cf3, 'Endurance', struct('progress', @(f, m) [])); s3 = r3.res;
corr3 = abs(s3.lat_g) > 0.5 * max(abs(s3.lat_g)); vs = sort(s3.V(corr3)); Vst = [vs(ceil(0.9 * numel(vs))), vs(end)];
[copT, copInfo] = optimizeCoP(cf3, @(c) mr003FsDirect(c, 'full', ctx, Vc, Tmin, c.aero.CoP_front_frac), Vst);
fprintf('aero balance target: CoP front share %.3f (static front %.3f); stability checked at %s m/s\n', copT, copInfo.ff, mat2str(Vst, 3));
disp(copInfo.history);
writetable(copInfo.history, fullfile(out, 'MR003_cop_scan.csv'));
save(fullfile(out, 'stage3.mat'), 'VB', 'T', 'AR', 'copT', 'copInfo', 'labels', 'pc', 'Ld', 'tr', 'RR', 'cr', 'X', 'best', 'P3');
fprintf('STAGE3 DONE %s\n', datestr(now));

function c = rig(c), c.structure.compliance.model = 'rigid'; end
function c = limiter(c)
c.powertrain.engine.redline_rpm = 14400;                % MaxxECU limiter at the end of the dyno curve
if isfield(c.powertrain, 'control'), c.powertrain = rmfield(c.powertrain, 'control'); end   % ideal slip, as the design runs
end
function v = ternary(c, a, b), if c, v = a; else, v = b; end, end
function c = setGeo(c, hf, hr)
c.geometry.hpFront = hf; c.geometry.hpRear = hr;
c.geometry.wheelbaseBallJoint_mm = hr.lower.ballJoint0(1) - hf.lower.ballJoint0(1);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
function [hf, hr] = loadGeo(name)
switch name
    case 'MR001', c = carMR001();
    case 'MR002', c = carMR002();
end
hf = c.geometry.hpFront; hr = c.geometry.hpRear;
end
function hp = translateX(hp, dx)
pts = {'wheel', 'center0'; 'upper', 'ballJoint0'; 'lower', 'ballJoint0'; 'tie', 'outer0'; 'pushrod', 'inboardOnArm'; ...
       'upper', 'axisPoint'; 'lower', 'axisPoint'; 'tie', 'inner0'; 'bellcrank', 'pivot'; 'bellcrank', 'pushrodArmPoint0'; ...
       'bellcrank', 'damperArmPoint0'; 'damper', 'chassisPoint'; 'driveshaft', 'inboardPoint'};
for k = 1:size(pts, 1)
    if isfield(hp, pts{k, 1}) && isfield(hp.(pts{k, 1}), pts{k, 2}), hp.(pts{k, 1}).(pts{k, 2}) = hp.(pts{k, 1}).(pts{k, 2}) + [dx 0 0]; end
end
for w = {'upper', 'lower'}, if isfield(hp.(w{1}), 'legPoints'), hp.(w{1}).legPoints = hp.(w{1}).legPoints + [dx 0 0]; end, end
end

function c = bestArb(c, RS)
% the ARB split the calibrated surface predicts best (mean over the aero configs) for this car's mass properties
P = massProperties(c); F = linspace(RS.lo(6), RS.hi(6), 15); Rr = linspace(RS.lo(7), RS.hi(7), 11); best = -inf;
for a = F
    for b = Rr
        v = mean(RS.predict([P.frontFraction, P.cgHeight_m, P.total_kg, c.geometry.wheelbase_m, c.chassis.torsionalStiffness_NmPerDeg, a, b]));
        if v > best, best = v; c.setup.arbFront_NmPerDeg = a; c.setup.arbRear_NmPerDeg = b; end
    end
end
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
