function out = stageCorners(spec, in, rc)
%STAGECORNERS MRSolve Step 7 (plan stage 4): the corners stage - suspension pickups that define the chassis
% (16 Nov 2026; design: docs/refactor/step7_corners_DESIGN.md). User decisions, 16 Nov 2026: the corners are priced on
% the MRSolve scorer with a front / rear polish; "Corners choose in window"; "the chassis was always meant to be defined
% by the pickups".
%
% MODES (stageOpts.corners.mode)
%   'evaluate'  (default) the car's own corners under the constraint set derived from ITS frame stations
%               (chassis/cornerConstraints): every corner metric and constraint row (opt/ranked/evaluateCornerR,
%               evaluateActuationR) and the half-shaft joints over every pose (opt/ranked/cvPosesR: inboard vs the diff
%               output axis, outboard vs the wheel spin axis, plunge) with the ISO 13920 mount tolerance
%   'reproduce' the r77 / r78 gate: the frozen MR002F corners under the constraints rebuilt from the MR002E stations with
%               the 5 Nov solve settings must give the saved solve metrics (reports/MR002F/solve_*_r7?_*.mat)
%   'optimize'  pickups first (16 Nov 2026): the Step 6 pick and its station WINDOW (stageOpts.corners.layoutRun = the
%               layoutMass optimize run), the corner boxes widened over the window (chassis/cornerConstraintsWindow), the
%               ranked solve per axle (opt/optimizeCornerRanked) on the targets priced by ranking v2 (fsScoreCar,
%               reports/ranking/ranking_v2c.mat via opt/ranked/rankedTargets), the half shafts over every pose, then the
%               stations the solved pickups define (opt/ranked/stationsFromPickups) and ONE Step 6 re-check of the frame
%               rules at those stations (checkFrameRules with the layout run's own rule options); optional direct
%               fsScoreCar of the proposal (.direct, default true). The F / R surrogate polish is not in yet.
% OPTIONS: mode, cc (cornerConstraints opts), travel_mm, cv (articulationMax_deg 12, plungeMax_mm 12,
%          outboardOffset_mm 0); optimize: layoutRun (required), rankingFile, nStarts (12), rng (0), seed ('car'),
%          rules (default: the layout run's stageOpts.layoutMass.rules), direct (true), ctx ('FS2027_ctx_v2c'),
%          carSet (n x 2 cell {dotted path, value} set on the Step 6 car first, e.g. the wheel's inner clearance radius)
% OUTPUT out: .specId .mode .stations (v, source) .constraints (CC, info) .front / .rear (metrics d, g, gMax, nViolated,
%          feasible, actuation) .cv (rear: cvPosesR + limits) .reproduce (reproduce mode: per-axle max |d - d_saved|)
%          optimize: .solve (per axle: feasible, gMax, time_s, stage reports) .targetsSource .hp (front / rear
%          hardpoints) .recheck (v, info, rules table, nFail, S) .car (the proposal: hardpoints + stations) .direct
if nargin == 0
    out = definition(); return
end
rc.checkCancel();
rc.progress(0, sprintf('buildCar(''%s'')', spec.id));
car = buildCar(spec.id);
B = frameBaseMR002E();
switch in.mode
    case 'reproduce'
        B.usisTol = 3; B.t11half = 2;                        % the 5 Nov tolerance settings of the r77 / r78 solves
        S = frameStations(B, struct('lean', 8));
        rd = fullfile(rc.codeRoot, 'reports', 'MR002F');
        ht = struct('front', readmatrix(fullfile(rd, 'hosts_front_v3.csv')), 'rear', readmatrix(fullfile(rd, 'hosts_rear_v3.csv')));
        cco = struct('lowBase', [false true], 'frontLegX', [-400 400], 'mhXShift', 3.5, 'hostTubes', ht, 'usisTol', 3, ...
            'keepOutClearance', 15, 'rearCage', false);        % the MR002F rule: RLFAI / RUFAI on the Main Hoop
        vSource = 'MR002E stations, the r77 / r78 solve settings (dev_mr002f_corner.m, archived)';
    case 'optimize'
        Lo = in.layout;                                  % the Step 6 run's stage output (inputs): pick, S, window, car
        car = Lo.optimize.car; S = Lo.S; W = getfield_or(Lo.optimize, 'window', []); cco = in.cc;   % no window: the pick only
        for k = 1:size(in.carSet, 1), car = setNested(car, in.carSet{k, 1}, in.carSet{k, 2}); end
        B.pedalBox = pedalBoxDefault(car);               % the Step 6 frame base (FS T 3.20.1 pedal box)
        vSource = sprintf('Step 6 run %s: pick + station window', in.layoutRun);
    otherwise
        if isfield(car, 'chassis') && isfield(car.chassis, 'stations') && isstruct(car.chassis.stations)
            v = car.chassis.stations; if isfield(v, 'v'), v = v.v; end
            vSource = 'car.chassis.stations';
        else
            v = struct(); vSource = 'MR002E base stations (the car carries none)';
        end
        B.pedalBox = pedalBoxDefault(car);               % as Step 6 (FS T 3.20.1: the bulkhead ahead of the pedal box)
        S = frameStations(B, v); cco = in.cc;
end
rc.progress(0.1, 'corner constraints from the stations');
if strcmp(in.mode, 'optimize')
    [CC, info] = cornerConstraintsWindow(S, W, car, cco); info.source = info.base.source; info.needs = info.base.needs;
else
    [CC, info] = cornerConstraints(S, car, cco);
end
f = fieldnames(CC); for k = 1:numel(f), car.chassis.(f{k}) = CC.(f{k}); end
if strcmp(in.mode, 'reproduce'), car.design.wheelRateTarget_Npmm = [35.62 42.07]; end
out = struct('specId', spec.id, 'specHash', spec.hash, 'mode', in.mode, ...
    'stations', struct('v', S.v, 'source', vSource), 'constraints', struct('CC', CC, 'source', {info.source}, 'needs', {info.needs}));
ax = {'front', 'rear'}; cs = struct(); hpf = {'hpFront', 'hpRear'};
if strcmp(in.mode, 'optimize')
    % the ranked solve per axle inside the window boxes (targets priced on the scorer by ranking v2 when the file exists)
    [T, tSrc] = rankedTargets(car, in.rankingFile); out.targetsSource = tSrc; out.window = info.planes;
    for a = 1:2
        if ~any(strcmp(in.axles, ax{a})), out.solve.(ax{a}) = struct('feasible', NaN, 'gMax', NaN, 'time_s', 0, 'cornerStages', [], 'actuationStages', []); out.hp.(ax{a}) = car.geometry.(hpf{a}); continue, end
        rc.checkCancel(); p0 = 0.15 + 0.2 * (a - 1);
        rc.progress(p0, sprintf('%s corner: ranked solve (%d starts, targets %s)', ax{a}, in.nStarts, tSrc));
        oo = struct('seed', in.seed, 'nStarts', in.nStarts, 'targets', T, 'rng', in.rng, ...
            'progress', @(m) rc.progress(p0, sprintf('%s corner: %s', ax{a}, m)), 'stages', in.rankedStages);
        if ~isempty(fieldnames(in.budget)), oo.budget = in.budget; end
        [hp, RR] = optimizeCornerRanked(car, ax{a}, oo);
        car.geometry.(hpf{a}) = hp;
        out.solve.(ax{a}) = struct('feasible', RR.feasible, 'gMax', RR.gMax, 'time_s', RR.time_s, ...
            'cornerStages', RR.cornerStages, 'actuationStages', RR.actuationStages);
        out.hp.(ax{a}) = hp;
    end
end
for a = 1:2
    rc.checkCancel(); rc.progress(0.55 + 0.1 * a, sprintf('%s corner: metrics and constraint rows', ax{a}));
    rp = rankedParams(car, ax{a});
    hp = car.geometry.(hpf{a});
    c = hpToCorner(hp, rp, ax{a}); cs.(ax{a}) = c;
    [d, g] = evaluateCornerR(c, rp);
    da = struct(); ga = [];
    if isfield(c, 'rocker') && ~isempty(c.rocker), [da, ga] = evaluateActuationR(c, rp); end
    [gb, bn] = boxRows(c, rp);                       % the per-point boxes are variable BOUNDS in the solver: checked here
    gAll = [g(:); ga(:); gb(:)];
    out.(ax{a}) = struct('metrics', d, 'g', g, 'actuation', da, 'gActuation', ga, 'gBox', gb, 'boxNames', {bn}, ...
        'gMax', max(gAll), 'nViolated', nnz(gAll > 1e-6), 'feasible', all(gAll <= 1e-6), ...
        'boxViolations', {bn(gb > 1e-6)});
end
% half shafts over every pose of the rear corner (inboard joint = the diff flange of the stations)
cvl = struct('articulationMax_deg', 12, 'plungeMax_mm', 12, 'outboardOffset_mm', 0);
fn = fieldnames(in.cv); for k = 1:numel(fn), cvl.(fn{k}) = in.cv.(fn{k}); end
pIn = [S.diff.x, B.diff.half, S.diff.z];
cvr = cvPosesR(cs.rear, pIn, in.travel_mm, struct('outboardOffset_mm', cvl.outboardOffset_mm));
cvr.limits = cvl;
cvr.g = [cvr.maxInboard_deg + cvr.angleTolerance_deg - cvl.articulationMax_deg; ...
         cvr.maxOutboard_deg + cvr.angleTolerance_deg - cvl.articulationMax_deg; ...
         max(abs(cvr.plungeRange_mm)) + cvr.lengthTolerance_mm - cvl.plungeMax_mm];
out.cv = cvr;
if strcmp(in.mode, 'optimize')
    % the stations the solved pickups define, then ONE Step 6 re-check of the frame rules there (same rule options)
    rc.progress(0.8, 'stations from the pickups; Step 6 frame-rule re-check');
    [v2, sInfo] = stationsFromPickups(cs.front, cs.rear, S, B);
    S2 = frameStations(B, v2);
    R2 = checkFrameRules(S2, in.rules);
    nF = nnz(~R2.table.pass & ismember(R2.table.kind, {'gate', 'pack'}));
    car.chassis.stations = v2;
    out.recheck = struct('v', v2, 'info', sInfo, 'rules', R2.table, 'nFail', nF, 'S', S2);
    out.car = car;
    out.direct = struct();
    if in.direct
        rc.checkCancel(); rc.progress(0.9, 'direct fsScoreCar of the proposal (pickups + stations)');
        Sd = fsScoreCar(car, in.ctx, 'qss');
        out.direct = struct('ctx', in.ctx.name, 'uncapped', Sd.pointsUncapped.total, 'capped', Sd.pointsCapped.total, ...
            'bars', Sd.bars, 'before', Lo.optimize.direct.after);
    end
end
if strcmp(in.mode, 'reproduce')
    sv = struct('front', 'solve_front_car_r77_act75v3.mat', 'rear', 'solve_rear_car_r78_act65v3.mat');
    for a = 1:2
        Ls = load(fullfile(rc.codeRoot, 'reports', 'MR002F', sv.(ax{a})), 'd1');
        fnd = fieldnames(Ls.d1); dev = 0;
        for k = 1:numel(fnd)
            x = Ls.d1.(fnd{k});
            if isnumeric(x) && isscalar(x) && isfinite(x) && isfield(out.(ax{a}).metrics, fnd{k})
                dev = max(dev, abs(out.(ax{a}).metrics.(fnd{k}) - x) / max(1, abs(x)));
            end
        end
        out.reproduce.(ax{a}) = dev;
    end
end
rc.progress(1, sprintf('front gMax %.3g, rear gMax %.3g; half shaft inboard %.1f / outboard %.1f deg (limit %g)%s', ...
    out.front.gMax, out.rear.gMax, cvr.maxInboard_deg, cvr.maxOutboard_deg, cvl.articulationMax_deg, ...
    ternary(isfield(out, 'recheck'), sprintf('; Step 6 re-check: %d row(s) fail', getfield_or(getfield_or(out, 'recheck', struct()), 'nFail', 0)), '')));
end

% ------------------------------------------------------------------------------------------------- helpers
function def = definition()
def = struct();
def.name = 'corners';
def.deps = {'fn:buildCar', 'fn:frameStations', 'fn:cornerConstraints', 'fn:cornerConstraintsWindow', 'fn:rankedParams', ...
    'fn:hpToCorner', 'fn:evaluateCornerR', 'fn:evaluateActuationR', 'fn:cvPosesR', 'fn:solveTravelR', 'fn:buildTolerance', ...
    'fn:optimizeCornerRanked', 'fn:rankedTargets', 'fn:stationsFromPickups', 'fn:checkFrameRules', 'fn:fsScoreCar', ...
    'car', 'chassis', 'opt', 'rules'};
def.needs = {};
def.options = {'mode', 'cc', 'travel_mm', 'cv', 'layoutRun', 'rankingFile', 'nStarts', 'rng', 'seed', 'rules', 'direct', 'ctx', 'carSet', 'budget', 'axles', 'rankedStages'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
if ~strcmp(spec.kind, 'name')
    error('MRSolve:corners:spec', 'Stage corners needs a spec NAME (buildCar(''%s'')).', spec.id);
end
in = struct();
in.mode = lower(char(getfield_or(sopts, 'mode', 'evaluate')));
if ~ismember(in.mode, {'evaluate', 'reproduce', 'optimize'})
    error('MRSolve:corners:mode', 'stageOpts.corners.mode must be ''evaluate'', ''reproduce'' or ''optimize''.');
end
in.cc = getfield_or(sopts, 'cc', struct());
in.travel_mm = getfield_or(sopts, 'travel_mm', [-30 30]);
in.cv = getfield_or(sopts, 'cv', struct());
key = struct('mode', in.mode, 'cc', in.cc, 'travel_mm', in.travel_mm, 'cv', in.cv);
if strcmp(in.mode, 'optimize')
    in.layoutRun = char(getfield_or(sopts, 'layoutRun', ''));
    if isempty(in.layoutRun)
        error('MRSolve:corners:layoutRun', 'optimize mode needs stageOpts.corners.layoutRun = a layoutMass optimize run id.');
    end
    J = jsondecode(fileread(fullfile(rc.codeRoot, 'runs', in.layoutRun, 'run.json')));
    st = J.stages(strcmp({J.stages.name}, 'layoutMass'));
    Lf = load(fullfile(rc.codeRoot, st.outputsPath)); fn = fieldnames(Lf); o = Lf.(fn{1}); if isfield(o, 'out'), o = o.out; end
    if ~strcmp(o.mode, 'optimize') || isempty(o.optimize)
        error('MRSolve:corners:layoutRun', 'run %s is not a layoutMass optimize run.', in.layoutRun);
    end
    in.layout = o;
    lr = struct(); try, lr = J.opts.stageOpts.layoutMass.rules; catch, end
    in.rules = getfield_or(sopts, 'rules', lr);
    in.rankingFile = char(getfield_or(sopts, 'rankingFile', fullfile(rc.codeRoot, 'reports', 'ranking', 'ranking_v2c.mat')));
    in.nStarts = getfield_or(sopts, 'nStarts', 12); in.rng = getfield_or(sopts, 'rng', 0);
    in.budget = getfield_or(sopts, 'budget', struct());      % lexOptimize budget overrides (smoke tests)
    in.seed = char(getfield_or(sopts, 'seed', 'car')); in.rankedStages = char(getfield_or(sopts, 'rankedStages', 'both'));   % hosts6 (17 Nov): 'actuation' = actuation-only re-solve
    % 17 Nov 2026: optimize only these axles; the others keep the Step 6 car's corner (MR003: MR002G's front, which the
    % forward-moved cockpit had made unreachable for the solver, is kept with the cockpit held)
    in.axles = cellstr(getfield_or(sopts, 'axles', {'front', 'rear'}));
    in.direct = logical(getfield_or(sopts, 'direct', true));
    in.carSet = getfield_or(sopts, 'carSet', cell(0, 2));   % {'geometry.rimInnerRadius_m', 0.159; ...} on the Step 6 car
    if isempty(in.carSet), in.carSet = cell(0, 2); end
    if isvector(in.carSet) && numel(in.carSet) == 2 && ischar(in.carSet{1}), in.carSet = reshape(in.carSet, 1, 2); end
    key.carSet = in.carSet;
    cx = getfield_or(sopts, 'ctx', 'FS2027_ctx_v2c');
    if isstruct(cx), in.ctx = cx; else, Lc = load(fullfile(rc.codeRoot, 'data', 'scoring', [char(cx) '.mat']), 'ctx'); in.ctx = Lc.ctx; end
    rk = ''; if isfile(in.rankingFile), rk = contentHash(fileread(in.rankingFile)); end
    key.layout = struct('run', in.layoutRun, 'cacheKey', st.cacheKey); key.ranking = struct('file', in.rankingFile, 'hash', rk);
    key.solve = struct('rankedStages', in.rankedStages, 'nStarts', in.nStarts, 'rng', in.rng, 'seed', in.seed, 'direct', in.direct, 'ctx', in.ctx.hash, 'budget', in.budget);
    key.rules = in.rules;
end
end

function g = gate(out)
w = {};
for a = {'front', 'rear'}
    o = out.(a{1});
    if ~o.feasible, w{end + 1} = sprintf('%s corner: %d constraint row(s) violated (gMax %.3g)%s', a{1}, o.nViolated, o.gMax, ...
        ternary(isempty(o.boxViolations), '', [' - outside the frame boxes: ' strjoin(o.boxViolations, ', ')])); end %#ok<AGROW>
end
cvOk = all(out.cv.g <= 1e-6);
if ~cvOk
    w{end + 1} = sprintf('half shaft over every pose: inboard %.2f / outboard %.2f deg + %.2f tolerance (limit %g), plunge %s + %g (limit %g)', ...
        out.cv.maxInboard_deg, out.cv.maxOutboard_deg, out.cv.angleTolerance_deg, out.cv.limits.articulationMax_deg, ...
        mat2str(out.cv.plungeRange_mm, 3), out.cv.lengthTolerance_mm, out.cv.limits.plungeMax_mm);
end
pass = out.front.feasible && out.rear.feasible && cvOk;
if strcmp(out.mode, 'optimize')
    if out.recheck.nFail > 0
        T = out.recheck.rules; bad = find(~T.pass & ismember(T.kind, {'gate', 'pack'}));
        for i = bad', w{end + 1} = sprintf('Step 6 re-check at the pickup stations: %s (%s) %.2f vs %s', T.check{i}, T.rule{i}, T.value(i), T.limit{i}); end %#ok<AGROW>
    end
    pass = pass && out.recheck.nFail == 0;
    w{end + 1} = sprintf(['stations from the pickups: FH X %.1f, MH base X %.1f (%s), rear cage front plane X %.1f, rear post X %.1f ' ...
        '(cage %.0f mm long; post shift %+.1f mm, no station variable yet)'], out.recheck.info.frontHoopX, out.recheck.info.mainHoopBaseX, ...
        ternary(out.recheck.info.rearCage, 'Step 6 pick', 'from RUFAI / RLFAI'), out.recheck.info.cageFrontX, out.recheck.info.rearPostX, ...
        out.recheck.info.cageLength_mm, out.recheck.info.postShift_mm);
    if isfield(out.direct, 'uncapped')
        w{end + 1} = sprintf('direct fsScoreCar: %.2f uncapped / %.2f capped (Step 6 pick %.2f / %.2f)', out.direct.uncapped, ...
            out.direct.capped, out.direct.before.uncapped, out.direct.before.capped);
    end
end
if strcmp(out.mode, 'reproduce')
    rep = max(out.reproduce.front, out.reproduce.rear) <= 1e-6;
    pass = out.front.feasible && out.rear.feasible && rep;    % the r77 / r78 gate: the CV check is reported, not gated
    w{end + 1} = sprintf('reproduction: max relative metric deviation front %.2g, rear %.2g', out.reproduce.front, out.reproduce.rear);
end
w = [w, cellfun(@(s) ['data needed: ', s], out.constraints.needs, 'UniformOutput', false)];
msg = sprintf('%s: front %s, rear %s; half shaft inboard %.1f / outboard %.1f deg', out.mode, ...
    ternary(out.front.feasible, 'feasible', 'INFEASIBLE'), ternary(out.rear.feasible, 'feasible', 'INFEASIBLE'), ...
    out.cv.maxInboard_deg, out.cv.maxOutboard_deg);
g = struct('pass', pass, 'message', msg, 'metrics', struct('frontGMax', out.front.gMax, 'rearGMax', out.rear.gMax, ...
    'cvInboard_deg', out.cv.maxInboard_deg, 'cvOutboard_deg', out.cv.maxOutboard_deg, 'cvOk', cvOk), 'warnings', {w});
end

function s = summary(out)
s = struct('specId', out.specId, 'mode', out.mode, 'stations', out.stations, ...
    'front', rmfield(out.front, {'g', 'gActuation', 'gBox'}), 'rear', rmfield(out.rear, {'g', 'gActuation', 'gBox'}), ...
    'cv', rmfield(out.cv, {'travel_mm', 'inboard_deg', 'outboard_deg', 'plunge_mm'}));
if strcmp(out.mode, 'optimize')
    s.targetsSource = out.targetsSource;
    s.solve = structfun(@(x) rmfield(x, {'cornerStages', 'actuationStages'}), out.solve, 'UniformOutput', false);
    s.recheck = struct('v', out.recheck.v, 'info', out.recheck.info, 'nFail', out.recheck.nFail); s.direct = out.direct;
end
end

function pb = pedalBoxDefault(car)
% the team pedal box as Step 6 uses it (stageLayoutMass>pedalBoxOf): FS T 3.20.1 puts the front bulkhead ahead of it
BT = buildTolerance(); i = find(cellfun(@(k) ~isempty(regexp('FS T 3.20.1 | Pedal box', k, 'once')), BT.rows(:, 1)), 1);
pb = struct('width', 240, 'depth', 330, 'height', 230, 'mcDepth', 110, 'mcHeight', 112, 'oversize', 20, 'clearance', BT.rows{i, 2});
if isfield(car, 'brakes') && isfield(car.brakes, 'pedalBox_mm') && isstruct(car.brakes.pedalBox_mm)
    f = fieldnames(car.brakes.pedalBox_mm);
    for k = 1:numel(f), pb.(f{k}) = car.brakes.pedalBox_mm.(f{k}); end
end
end

function [g, names] = boxRows(c, rp)
% per-point frame boxes (rp.cornerBox: [lo; hi] rows of [x y z]) as constraint values: max(lo - p, p - hi) per point
map = {'upper_mf', 'upper', 'mf'; 'upper_mr', 'upper', 'mr'; 'lower_mf', 'lower', 'mf'; 'lower_mr', 'lower', 'mr'; 'tie_inner', 'tie', 'inner'};
g = zeros(0, 1); names = {};
cb = getfield_or(rp, 'cornerBox', struct());
for k = 1:size(map, 1)
    if ~isfield(cb, map{k, 1}) || ~isfield(c, map{k, 2}) || ~isfield(c.(map{k, 2}), map{k, 3}), continue, end
    bx = cb.(map{k, 1}); p = c.(map{k, 2}).(map{k, 3});
    g(end + 1, 1) = max([bx(1, :) - p, p - bx(2, :)]); names{end + 1} = map{k, 1}; %#ok<AGROW>
end
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end

