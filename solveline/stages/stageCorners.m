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
%   'optimize'  (next) ranking v2 on fsScoreCar, the ranked solve per axle inside the Step 6 station window
%               (chassis/cornerConstraintsWindow), the front / rear polish, stations from the pickups
%               (opt/ranked/stationsFromPickups), one Step 6 re-check
% OPTIONS: mode, cc (cornerConstraints opts), travel_mm, cv (articulationMax_deg 12, plungeMax_mm 12,
%          outboardOffset_mm 0), saved (reproduce: struct front / rear = solve .mat names)
% OUTPUT out: .specId .mode .stations (v, source) .constraints (CC, info) .front / .rear (metrics d, g, gMax, nViolated,
%          feasible, actuation) .cv (rear: cvPosesR + limits) .reproduce (reproduce mode: per-axle max |d - d_saved|)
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
        cco = struct('lowBase', [false true], 'frontLegX', [-400 400], 'mhXShift', 3.5, 'hostTubes', ht, 'usisTol', 3, 'keepOutClearance', 15);
        vSource = 'MR002E stations, the r77 / r78 solve settings (dev_mr002f_corner.m, archived)';
    otherwise
        if isfield(car, 'chassis') && isfield(car.chassis, 'stations') && isfield(car.chassis.stations, 'v')
            v = car.chassis.stations.v; vSource = 'car.chassis.stations';
        else
            v = struct(); vSource = 'MR002E base stations (the car carries none)';
        end
        S = frameStations(B, v); cco = in.cc;
end
rc.progress(0.2, 'corner constraints from the stations');
[CC, info] = cornerConstraints(S, car, cco);
f = fieldnames(CC); for k = 1:numel(f), car.chassis.(f{k}) = CC.(f{k}); end
if strcmp(in.mode, 'reproduce'), car.design.wheelRateTarget_Npmm = [35.62 42.07]; end
out = struct('specId', spec.id, 'specHash', spec.hash, 'mode', in.mode, ...
    'stations', struct('v', S.v, 'source', vSource), 'constraints', struct('CC', CC, 'source', {info.source}, 'needs', {info.needs}));
ax = {'front', 'rear'}; cs = struct();
for a = 1:2
    rc.checkCancel(); rc.progress(0.2 + 0.3 * a, sprintf('%s corner: metrics and constraint rows', ax{a}));
    rp = rankedParams(car, ax{a});
    hp = car.geometry.(ternary(a == 1, 'hpFront', 'hpRear'));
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
rc.progress(1, sprintf('front gMax %.3g, rear gMax %.3g; half shaft inboard %.1f / outboard %.1f deg (limit %g)', ...
    out.front.gMax, out.rear.gMax, cvr.maxInboard_deg, cvr.maxOutboard_deg, cvl.articulationMax_deg));
end

% ------------------------------------------------------------------------------------------------- helpers
function def = definition()
def = struct();
def.name = 'corners';
def.deps = {'fn:buildCar', 'fn:frameStations', 'fn:cornerConstraints', 'fn:rankedParams', 'fn:hpToCorner', ...
    'fn:evaluateCornerR', 'fn:evaluateActuationR', 'fn:cvPosesR', 'fn:solveTravelR', 'fn:buildTolerance', 'car', 'chassis', 'opt'};
def.needs = {};
def.options = {'mode', 'cc', 'travel_mm', 'cv'};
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
if ~ismember(in.mode, {'evaluate', 'reproduce'})
    error('MRSolve:corners:mode', 'stageOpts.corners.mode must be ''evaluate'' or ''reproduce'' (''optimize'' is next).');
end
in.cc = getfield_or(sopts, 'cc', struct());
in.travel_mm = getfield_or(sopts, 'travel_mm', [-30 30]);
in.cv = getfield_or(sopts, 'cv', struct());
key = struct('mode', in.mode, 'cc', in.cc, 'travel_mm', in.travel_mm, 'cv', in.cv);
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
