% dev_mr003_stage3 (2 Nov 2026): MR003 STEP 3 - pick the corner solves, benchmark against MR001 / MR002 / MR002E
% under IDENTICAL assumptions, compliance + load + 7-DOF checks, export the CAD package to reports/MR003/.
% Identical assumptions for every car: CAD-informed masses (MR002E rows; MR003 its own station layout), rigid links,
% ideal slip, rev limiter 14,400 rpm (end of the dyno curve), K = MR002E 2302 N m/deg (MR003: FE-scaled), the same
% bench, all three aero configs (full: CoP = static front fraction).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
out = fullfile(root, 'reports', 'MR003');
fprintf('MR003 stage 3 start %s\n', datestr(now));
L = load(fullfile(out, 'stage1c_surface.mat')); ctx = L.ctx; cfg = L.cfg;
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
best = struct('p', -inf);
for i = 1:numel(fronts)
    for j = 1:numel(rears)
        c = car0; c.geometry.hpFront = sv.(fronts{i}).hp; c.geometry.hpRear = sv.(rears{j}).hp;
        c.geometry.wheelbaseBallJoint_mm = c.geometry.hpRear.lower.ballJoint0(1) - c.geometry.hpFront.lower.ballJoint0(1);
        p = arrayfun(@(q) eventPoints('points', aeroConfig(prep(c), cfg{q}), ctx), 1:numel(cfg));
        ok = sv.(fronts{i}).RR.feasible && sv.(rears{j}).RR.feasible;
        fprintf('combo %-14s + %-12s feasible %d points %s mean %.2f\n', fronts{i}, rears{j}, ok, mat2str(p, 5), mean(p));
        if ok && mean(p) > best.p, best = struct('p', mean(p), 'f', fronts{i}, 'r', rears{j}, 'pts', p); end
    end
end
hpFront = sv.(best.f).hp; hpRear = sv.(best.r).hp; label = sprintf('MR003 designed geometry (%s + %s), %s', best.f, best.r, datestr(now, 'yyyy-mm-dd HH:MM'));
save(fullfile(out, 'MR003_geometry.mat'), 'hpFront', 'hpRear', 'label');
car3 = carMR003();
% --- 2. benchmark -------------------------------------------------------------
ref = carMR002Eref();
geo = @(name) loadGeo(name);
[g1f, g1r] = geo('MR001'); [g2f, g2r] = geo('MR002');
mk = @(hf, hr) setGeo(ref, hf, hr);
cars = {mk(g1f, g1r), mk(g2f, g2r), ref, mk(hpFront, translateX(hpRear, ref.geometry.wheelbase_m * 1000 - car3.geometry.wheelbase_m * 1000)), car3};
labels = {'MR001 geom (CAD mass)', 'MR002 geom (CAD mass)', 'MR002E', 'MR003 geom on MR002E layout', 'MR003'};
val = nan(numel(cars), numel(cfg)); T = cell(numel(cars), numel(cfg));
for i = 1:numel(cars)
    for q = 1:numel(cfg)
        [val(i, q), info] = eventPoints('points', aeroConfig(prep(cars{i}), cfg{q}), ctx); T{i, q} = info.times;
    end
    fprintf('%-30s points %s mean %.2f | full aero [acc skid ax endLap] %s\n', labels{i}, mat2str(val(i, :), 5), mean(val(i, :)), mat2str(T{i, 3}, 5));
end
V = array2table([val mean(val, 2)], 'VariableNames', [cfg {'mean'}], 'RowNames', labels); disp(V);
% --- 3. compliance check (derived links) -------------------------------------
cd3 = car3; cd3.structure.compliance.model = 'derived'; cdE = ref; cdE.structure.compliance.model = 'derived';
pc = [eventPoints('points', aeroConfig(lim(cdE), 'full'), ctx), eventPoints('points', aeroConfig(lim(cd3), 'full'), ctx)];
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
        t0 = tic; o = runEvent(aeroConfig(prep(fin{i}), 'full'), 'Autocross', struct('model', 'transient', 'progress', @(f, m) [])); tr(i) = o.res.lap_time;
        fprintf('7-DOF autocross %s: %.3f s (%.0f s wall)\n', ternary(i == 1, 'MR002E', 'MR003'), tr(i), toc(t0));
    catch ME
        fprintf('7-DOF autocross failed: %s\n', ME.message);
    end
end
% --- 6. rules + export -------------------------------------------------------
Ly = load(fullfile(out, 'MR003_layout.mat'));
RR = checkFrameRules(Ly.S); disp(RR.table(:, 1:6));
cr = checkRules(lim(car3)); disp(cr.table);
X = exportFrameVariables(car3, Ly.S, Ly.B, fullfile(out, 'MR003_variables.txt'));
disp(X.tabs);
writetable(X.tabs(:, {'pickup', 'tube', 'tab_mm', 'pass_8_25'}), fullfile(out, 'MR003_tab_lengths.csv'));
writetable(RR.table, fullfile(out, 'MR003_frame_rules.csv'));
writetable(V, fullfile(out, 'MR003_benchmark.csv'), 'WriteRowNames', true);
P3 = massProperties(car3); writetable(P3.table, fullfile(out, 'MR003_mass_table.csv'));
save(fullfile(out, 'stage3.mat'), 'V', 'T', 'labels', 'pc', 'Ld', 'tr', 'RR', 'cr', 'X', 'best', 'P3');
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
