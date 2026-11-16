function out = stageLayoutMass(spec, in, rc)
%STAGELAYOUTMASS Derive stage 3 'Layout + mass' (refactor Step 6, 15 Nov 2026): the frame stations, the powertrain
% block, the mass properties and the packaging / FS 2027 frame-rule verdict of a car spec.
%
%   def = stageLayoutMass()               stage definition (runSolveline reads it)
%   out = stageLayoutMass(spec, in, rc)   run the stage (called by runSolveline)
%
% Design: docs/refactor/step6_layoutMass_DESIGN.md (plan stage 3, open-question answers A-E of 15 Nov 2026).
%
% MODES (stageOpts.layoutMass.mode)
%   'evaluate' (default)  the spec's OWN stations (car.chassis.stations if the spec carries them, else the MR002E CAD
%                         base layout chassis/frameBaseMR002E, which MR002E..MR002G are drawn on), no search: rules,
%                         packaging, frame FE, mass properties per aero configuration, unsprung model, half shafts.
%                         This is the legacy mode: it reproduces MR002F's stations exactly (stations.dd from the CAD
%                         diff row) and changes nothing in the car.
%   'optimize'            Step 6 part 2: the station search (opt/optimizeFrameLayout: patternsearch multistart on the
%                         stations + the free component positions + the aero balance, FS 2027 frame rules and the CV
%                         limits as HARD constraints, beam-FE frame mass / torsion) over a Gaussian-process response
%                         surface of fsScoreCar points in [frontFraction cgHeight_m totalMass_kg wheelbase_m K_NmPerDeg
%                         CoP] (built by tests/results/s6_surface_job.m on FS2027_ctx_v2b; .surfaceFile), then the
%                         proposal is re-scored DIRECTLY with fsScoreCar (the surface is only trusted inside its box).
%                         The engine / diff HEIGHT and PITCH variables and the intake / exhaust envelopes are part 3.
%
% STAGE OPTIONS (all optional)
%   .mode      'evaluate' | 'optimize'
%   .configs   aero configurations to report (default {'none','front','full'}, aero/aeroConfig)
%   .rules     checkFrameRules options (default struct(): FS 2027 rules, design margins, ISO 13920 build tolerance)
%   .surfaceFile   optimize: the surface samples (.mat with R, X, lo, hi, names; default
%                  tests/results/s6_surface.mat under the code root)
%   .search    optimize: optimizeFrameLayout options merged over the defaults (nStarts 8, maxEvals 4000, wIzz 0.15)
%   .ctx       optimize: the context of the direct re-score (default 'FS2027_ctx_v2c')
%   .direct    optimize: re-score the proposal directly (default true; false for dry runs)
%   .surfaceFit optimize: 'times' (default: one GP per event / course time, scored by fsScoreTimes) | 'points'
%   .refineCop optimize: choose the aero balance of the reference AND the proposal by a direct golden-section search
%              (default true; ~8-10 scores each)
%   .cv        CV joint limits (fields override the defaults): .articulationMax_deg (gate, default 12),
%              .articulationReport_deg (reported margin, default car.chassis.cvMaxAngle_deg = 22), .plungeMax_mm (gate,
%              +/- about static, default 12), .travel_mm [rebound jounce] wheel travel swept (default
%              car.design.travelDesign_mm, else [-25 25], FS T 2.5.1 minimum). DEFAULTS ARE TYPICAL PUBLISHED VALUES, not a
%              rated joint (user, 15 Nov 2026): RCV Performance FSAE axle kit 'about 12 degrees'; Design Judges FSAE axle
%              guide: tripods 'usually max at about 12'; Taylor Race small tripod 22 deg 'at full power'; GKN motorsport
%              plunging joints +/-8 (standard) to +/-20 mm (deep plunge). Replace with the chosen joint's rating.
%
% OUTPUT out (mm, deg, kg, m, N m/deg)
%   .specId .specHash .mode
%   .stations     the station variables v (dxD dzH dFH dMH lean gE L dd) and their source
%   .S            frameStations output (every station the CAD needs)
%   .rules        table (rule, check, value, limit, sense, pass, kind, note, margin): with build tolerance
%   .rulesAsDrawn same rows without the build tolerance (legal as drawn?)
%   .frameFE      structure/frameTorsionFE on the stations: K_NmPerDeg (beam model), mass_kg (tube mass)
%   .frame        the spec's frame row mass and its torsional stiffness (what the lap sim uses)
%   .mass         per config: config, total_kg, frontFraction, cgHeight_m, Izz/Ixx/Iyy_kgm2 (mass/massProperties)
%   .unsprung     mass/unsprungModel: total_kg, front_kg / rear_kg per corner
%   .halfShaft    inboard joint (diff flange) and outboard (wheel centre) points, static plan / elevation angle,
%                 articulation (shaft vs the diff output axis, car Y) and plunge (length change) over the wheel-travel
%                 sweep: .travel_mm .articulation_deg .plunge_mm (1 x n), .maxArticulation_deg, .plungeRange_mm,
%                 .engineClear_mm, .cvLimits. Pure heave of the wheel centre at fixed Y (no camber gain / scrub, no roll
%                 of the body): the corner kinematics (Step 7) replace the sweep with every solved pose and add the
%                 OUTBOARD joint (shaft vs the cambered spin axis).
%   .needs        data the optimize mode will need from the team (cell of text)
%
% GATE: every 'gate' (FS 2027) and 'pack' (team packaging) row passes WITH the design margin and the build tolerance,
% and the half shafts stay inside the CV limits over the travel sweep (articulation and plunge, HARD - user, 15 Nov
% 2026). Rows that pass only as drawn are listed as warnings.
if nargin == 0
    out = definition(); return
end
rc.checkCancel();
rc.progress(0, sprintf('buildCar(''%s'')', spec.id));
car = buildCar(spec.id);
B = frameBaseMR002E();
[B.pedalBox, pbSrc] = pedalBoxOf(car);   % 16 Nov 2026: FS T 3.20.1 - the front bulkhead sits ahead of the team pedal box
opt = [];
if strcmp(in.mode, 'optimize')
    [car, opt] = optimizeLayout(car, B, in, rc);
end
[v, vSource] = stationsOf(car, B);
S = frameStations(B, v);
rc.progress(0.2, 'frame rules (FS 2027, with build tolerance and as drawn)');
Rt = checkFrameRules(S, in.rules);
r0 = in.rules; r0.tolerance = false; Ra = checkFrameRules(S, r0);
rc.checkCancel();
rc.progress(0.4, 'frame beam FE (torsion, tube mass)');
T = frameTorsionFE(S);
rc.progress(0.7, 'mass properties per aero configuration');
M = struct('config', {}, 'total_kg', {}, 'frontFraction', {}, 'cgHeight_m', {}, 'Izz_kgm2', {}, 'Ixx_kgm2', {}, 'Iyy_kgm2', {});
for k = 1:numel(in.configs)
    P = massProperties(aeroConfig(car, in.configs{k}));
    M(k) = struct('config', in.configs{k}, 'total_kg', P.total_kg, 'frontFraction', P.frontFraction, ...
        'cgHeight_m', P.cgHeight_m, 'Izz_kgm2', P.Izz_kgm2, 'Ixx_kgm2', getfield_or(P, 'Ixx_kgm2', NaN), ...
        'Iyy_kgm2', getfield_or(P, 'Iyy_kgm2', NaN));
end
U = unsprungModel(car);
C = car.mass.components; iF = find(strncmpi({C.name}, 'Chassis frame', 13), 1);
frame = struct('row', '', 'mass_kg', NaN, 'K_NmPerDeg', car.chassis.torsionalStiffness_NmPerDeg);
if ~isempty(iF), frame.row = C(iF).name; frame.mass_kg = C(iF).mass_kg; end
cv = cvLimits(car, in.cv);
hs = halfShaftSweep(car, B, S, cv);
needs = {['CV joint rating: the limits are TYPICAL published values (articulation <= ' sprintf('%g', cv.articulationMax_deg) ...
    ' deg, plunge +/- ' sprintf('%g', cv.plungeMax_mm) ' mm), not the chosen joint''s - ask the joint supplier for its rated angle and plunge']};
needs{end + 1} = 'intake and exhaust layout intent (restrictor / plenum / runners; header / collector / muffler route)';
needs{end + 1} = 'frame member logic for the beam FE (dedicated session, open question 3)';
if ~strcmp(pbSrc, 'car.brakes.pedalBox_mm')
    needs{end + 1} = 'pedal box dimensions as car data (car.brakes.pedalBox_mm): the team default (240 x 330 x 230, MCs 110 x 112, +20 mm) is used';
end
out = struct();
out.specId = spec.id;
out.specHash = spec.hash;
out.mode = in.mode;
out.stations = struct('v', S.v, 'source', vSource);
out.S = S;
out.rules = Rt.table;
out.rulesAsDrawn = Ra.table;
out.frameFE = struct('K_NmPerDeg', T.K_NmPerDeg, 'mass_kg', T.mass_kg);
out.frame = frame;
out.mass = M;
out.unsprung = struct('total_kg', U.total_kg, 'front_kg', U.front_kg, 'rear_kg', U.rear_kg);
out.halfShaft = hs;
out.needs = needs;
out.optimize = opt;
rc.progress(1, sprintf('%d rule / packaging rows fail with tolerance (%d as drawn); half shaft up to %.1f deg (limit %g)', ...
    nFail(Rt.table), nFail(Ra.table), hs.maxArticulation_deg, cv.articulationMax_deg));
end

% ------------------------------------------------------------------------------------------------- helpers
function [v, src] = stationsOf(car, B)
% the spec's stations: car.chassis.stations (a later spec revision written by the optimize mode) or the CAD base, with
% the diff X read from the car's differential row (MR002E..G: 1712 mm, 162 mm behind the rear axle)
v = struct('dxD', 0, 'dzH', 0, 'dFH', 0, 'dMH', 0, 'lean', B.mh.lean, 'gE', 0, 'L', B.L0, 'dd', B.diff.x - B.L0, ...
    'dzE', 0, 'thE', 0, 'dzd', 0);
src = 'MR002E CAD base layout (chassis/frameBaseMR002E)';
if isfield(car, 'chassis') && isfield(car.chassis, 'stations') && isstruct(car.chassis.stations)
    f = fieldnames(car.chassis.stations);
    for k = 1:numel(f), v.(f{k}) = car.chassis.stations.(f{k}); end
    src = 'car.chassis.stations (spec)'; return
end
L = 1000 * car.geometry.wheelbase_m;
if abs(L - B.L0) > 0.5
    error('MRSolve:layoutMass:stations', ['Spec wheelbase %.1f mm is not the CAD base %.1f mm and the spec carries no ' ...
        'chassis.stations: its frame stations are unknown.'], L, B.L0);
end
C = car.mass.components; iD = find(strncmpi({C.name}, 'Differential', 12), 1);
if ~isempty(iD), v.dd = C(iD).x_mm - B.L0; src = [src, '; diff X from the car''s differential row']; end
end

function [carOut, opt] = optimizeLayout(car, B, in, rc)
% the station search over the fsScoreCar surface, then the direct re-score of the proposal (see the header, MODES)
f = in.surfaceFile;
if ~isfile(f), error('MRSolve:layoutMass:surface', 'Surface samples %s not found (run tests/results/s6_surface_job.m).', f); end
L = load(f); ok = [L.R.ok]';
X = L.X(ok, :); Y = [L.R(ok).uncapped]'; lo = L.lo; hi = L.hi;
rc.progress(0.05, sprintf('GP surface on %d samples (%s)', nnz(ok), strjoin(L.names, ', ')));
code = @(x) 2 * (x - lo) ./ (hi - lo) - 1;
hold = [];
Rk = L.R(ok);
useTimes = strcmp(in.surfaceFit, 'times') && isfield(Rk, 'times') && all(arrayfun(@(r) isstruct(r.times), Rk));
if useTimes
    % 16 Nov 2026: fit the EVENT TIMES (one GP per accel / skidpad / course time) and score the predicted times with
    % fsScoreTimes - the times are smooth in the layout inputs, the points carry the scoring formula's kinks and caps
    % (the points GP on s6_surface2 had LOO 12 pts and put the CoP axis at 0.33; stageMonteCarlo fits times for the
    % same reason)
    t1 = Rk(1).times; nA = numel(t1.autocross_s); nE = numel(t1.endurance_s);
    Tm = cell2mat(arrayfun(@(r) [r.times.accel_s, r.times.skidpad_s, r.times.autocross_s(:)', r.times.endurance_s(:)'], Rk, 'UniformOutput', false));
    G = gpSurrogate(code(X), Tm);
    toTimes = @(t) struct('accel_s', t(1), 'skidpad_s', t(2), 'autocross_s', t(3:2 + nA), 'endurance_s', t(3 + nA:2 + nA + nE));
    ptsOf = @(t) scoreTotal(toTimes(t), in.ctx);
    looPts = arrayfun(@(i) ptsOf(Tm(i, :) - G.loo(i, :)), (1:size(Tm, 1))');
    G.rmsLoo = sqrt(mean((looPts - Y) .^ 2));                % in POINTS, comparable with the points fit
    RS = struct('lo', lo, 'hi', hi, 'names', {L.names}, 'predict', @(x) predictPts(G, code(x), ptsOf));
    fitText = sprintf('times GP (%d responses), points LOO rms %.2f', size(Tm, 2), G.rmsLoo);
else
    G = gpSurrogate(code(X), Y);
    if isfield(L, 'isHold') && any(L.isHold(ok))
        h = L.isHold(ok); Gf = gpSurrogate(code(X(~h, :)), Y(~h));
        e = Y(h) - gpSurrogate(Gf, code(X(h, :))); hold = struct('n', nnz(h), 'rms_pts', sqrt(mean(e .^ 2)), 'max_pts', max(abs(e)));
    end
    RS = struct('lo', lo, 'hi', hi, 'names', {L.names}, 'predict', @(x) gpSurrogate(G, code(x)));
    fitText = sprintf('points GP, LOO rms %.2f', G.rmsLoo);
end
rc.progress(0.1, fitText);
cv = cvLimits(car, in.cv);
so = struct('configs', {{'full'}}, 'nStarts', 8, 'maxEvals', 4000, 'wIzz', 0.15, 'rules', struct('fast', true), 'window', true, ...
    'cv', cv, 'cvCar', car, 'base', B, 'refSetupX', car.aero.CoP_front_frac);
fs = fieldnames(in.search); for k = 1:numel(fs), so.(fs{k}) = in.search.(fs{k}); end
rc.progress(0.15, sprintf('station search (%d starts)', so.nStarts));
rc.checkCancel();
[carOut, R] = optimizeFrameLayout(car, RS, so);
cop = R.setupX(1);
carOut.aero.CoP_front_frac = cop;
carOut.chassis.stations = R.v;
rc.progress(0.8, 'direct fsScoreCar of the proposal');
rc.checkCancel();
copRef = car.aero.CoP_front_frac; copScan = struct('ref', [], 'out', []);
if in.direct && in.refineCop
    % 16 Nov 2026: the aero balance is chosen DIRECTLY (golden section on fsScoreCar, CoP in [0.33 0.51]) for both
    % the reference and the proposal - the surface's CoP axis is the least trustworthy (a 46-point adaptive surface
    % put it at 0.33 where the direct scan finds ~0.47), and a fair layout comparison gives both cars their best CoP
    rc.progress(0.82, 'direct aero-balance refinement (reference)');
    [copRef, copScan.ref] = bestCop(car, in.ctx);
    rc.progress(0.9, 'direct aero-balance refinement (proposal)');
    [cop, copScan.out] = bestCop(carOut, in.ctx); carOut.aero.CoP_front_frac = cop;
end
if in.direct
    cr = car; cr.aero.CoP_front_frac = copRef;
    S0 = fsScoreCar(cr, in.ctx, 'qss'); S1 = fsScoreCar(carOut, in.ctx, 'qss');
else                                            % dry runs / tests: no direct re-score
    nanS = struct('pointsUncapped', struct('total', NaN), 'pointsCapped', struct('total', NaN), 'bars', [NaN NaN]);
    S0 = nanS; S1 = nanS;
end
P = massProperties(aeroConfig(carOut, 'full', struct('cop', cop)));
opt = struct('surface', struct('file', f, 'nSamples', nnz(ok), 'rmsLoo_pts', G.rmsLoo, 'holdOut', hold, 'fit', fitText, ...
        'lo', lo, 'hi', hi, 'names', {L.names}), ...
    'search', rmfield(so, intersect(fieldnames(so), {'cvCar', 'base'})), 'predictedRef_pts', R.ref.pred.full, ...
    'copRef', copRef, 'copScan', copScan, 'surfaceCop', R.setupX(1), 'car', carOut, 'v', R.v, 'feasible', R.feasible, ...
    'cop', cop, 'predicted_pts', R.pred.full, 'lines', {R.lines}, 'moves', R.moves, 'window', getfield_or(R, 'window', []), ...
    'direct', struct('ctx', in.ctx.name, 'before', struct('uncapped', S0.pointsUncapped.total, 'capped', S0.pointsCapped.total, ...
        'bars', S0.bars), 'after', struct('uncapped', S1.pointsUncapped.total, 'capped', S1.pointsCapped.total, 'bars', S1.bars)), ...
    'mass', struct('total_kg', P.total_kg, 'frontFraction', P.frontFraction, 'cgHeight_m', P.cgHeight_m, 'Izz_kgm2', P.Izz_kgm2), ...
    'K_NmPerDeg', carOut.chassis.torsionalStiffness_NmPerDeg, 'wheelbase_m', carOut.geometry.wheelbase_m, ...
    'note', ['proposal only: a child spec (Revisions stage) carries it; the rear corner is TRANSLATED with the wheelbase, ' ...
        'its hardpoints are re-solved by the corner stage (Step 7)']);
end

function v = scoreTotal(t, ctx)
R = fsScoreTimes(t, ctx, false); v = R.totalUncapped;
end

function p = predictPts(G, Z, ptsOf)
T = gpSurrogate(G, Z); p = zeros(size(T, 1), 1);
for i = 1:size(T, 1), p(i) = ptsOf(T(i, :)); end
end

function [cop, scan] = bestCop(c, ctx)
% golden-section search of the uncapped points over the front aero share (fsScoreCar, bars re-optimised each time)
scan = zeros(0, 2);
    function J = f(x)
        cc = c; cc.aero.CoP_front_frac = x; S = fsScoreCar(cc, ctx, 'qss'); J = -S.pointsUncapped.total;
        scan(end + 1, :) = [x, -J];
    end
[cop, ~] = fminbnd(@f, 0.33, 0.51, optimset('TolX', 0.01));
[~, i] = max(scan(:, 2)); cop = scan(i, 1);
end

function cv = cvLimits(car, given)
tr = [-25 25];
if isfield(car, 'design') && isfield(car.design, 'travelDesign_mm') && numel(car.design.travelDesign_mm) == 2
    tr = car.design.travelDesign_mm;
end
rep = 22;
if isfield(car, 'chassis') && isfield(car.chassis, 'cvMaxAngle_deg'), rep = car.chassis.cvMaxAngle_deg; end
BT = buildTolerance();
% 16 Nov 2026 (user: tolerances per the relevant standards): the as-built shaft angle and length carry the ISO 13920
% class B position tolerances of both joint mounts (diff carriers +-2, wheel centre from the pickups +-2): the angle
% check adds atan(4 / L) (~0.55 deg on a 420 mm shaft), the plunge check adds the 4 mm length tolerance
cv = struct('articulationMax_deg', 12, 'articulationReport_deg', rep, 'plungeMax_mm', 12, 'travel_mm', tr, ...
    'toleranceMount_mm', BT.lin(300) + BT.lin(300), ...
    'source', ['typical published values (user decision 15 Nov 2026: 12 deg design, 22 deg reported): RCV Performance ' ...
    'FSAE axle kit ~12 deg; Design Judges FSAE axle guide ~12 deg for tripods; Taylor Race small tripod 22 deg at full ' ...
    'power (car.chassis.cvMaxAngle_deg); GKN motorsport plunging joints +/-8..20 mm']);
if isstruct(given)
    f = fieldnames(given);
    for k = 1:numel(f), cv.(f{k}) = given.(f{k}); end
end
end

function [pb, src] = pedalBoxOf(car)
% The team floor-mount 3-pedal box (supplier top view, 5 Nov 2026: 240 w x 330 d x 230 h, master cylinders 110 deep x
% 112 high ahead of the pedal arms, +20 mm envelope for adjustment and travel; pads at the Percy toe). frameStations
% pushes the front bulkhead ahead of it and checkFrameRules gates FS T 3.20.1 (pedals and master cylinders behind the
% bulkhead rear plane AND >= 25 mm behind the AIP). 16 Nov 2026: Step 6 had run without it - frameBaseMR002E carries
% no pedal box (MR002E predates the team box; MR002F's CAD pushed its bulkhead -300 -> -444.6 for it, dev_mr002f_corner)
% - so every Step 6 candidate kept the bulkhead ~120 mm behind where FS T 3.20.1 puts it. clearance = the ISO 13920
% class B tolerance of the pedal-tray-to-bulkhead dimension (chassis/buildTolerance, FS T 3.20.1 row: 120-400, +-2) that
% the rule row adds.
BT = buildTolerance(); i = find(cellfun(@(k) ~isempty(regexp('FS T 3.20.1 | Pedal box', k, 'once')), BT.rows(:, 1)), 1);
pb = struct('width', 240, 'depth', 330, 'height', 230, 'mcDepth', 110, 'mcHeight', 112, 'oversize', 20, 'clearance', BT.rows{i, 2});
src = 'team pedal box default (stageLayoutMass>pedalBoxOf)';
if isfield(car, 'brakes') && isfield(car.brakes, 'pedalBox_mm') && isstruct(car.brakes.pedalBox_mm)
    f = fieldnames(car.brakes.pedalBox_mm);
    for k = 1:numel(f), pb.(f{k}) = car.brakes.pedalBox_mm.(f{k}); end
    src = 'car.brakes.pedalBox_mm';
end
end

function n = nFail(T)
n = nnz(~T.pass & ismember(T.kind, {'gate', 'pack'}));
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct();
def.name = 'layoutMass';
def.deps = {'fn:buildCar', 'fn:frameStations', 'fn:optimizeFrameLayout', 'fn:gpSurrogate', 'fn:fsScoreCar', 'fn:frameLayoutApply', 'fn:frameBaseMR002E', 'fn:checkFrameRules', 'fn:frameTorsionFE', ...
    'fn:massProperties', 'fn:unsprungModel', 'fn:aeroConfig', 'fn:halfShaftSweep', 'car', 'chassis', 'mass', 'rules', 'structure', 'util'};
def.needs = {};                                % Step 5 'car' stage: {'car'}
def.options = {'mode', 'configs', 'rules', 'cv', 'surfaceFile', 'search', 'ctx', 'direct', 'refineCop', 'surfaceFit'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
if ~strcmp(spec.kind, 'name')
    error('MRSolve:layoutMass:spec', 'Stage layoutMass needs a spec NAME (buildCar(''%s'')).', spec.id);
end
in = struct();
in.mode = lower(char(getfield_or(sopts, 'mode', 'evaluate')));
if ~ismember(in.mode, {'evaluate', 'optimize'})
    error('MRSolve:layoutMass:mode', 'stageOpts.layoutMass.mode must be ''evaluate'' or ''optimize''.');
end
in.configs = getfield_or(sopts, 'configs', {'none', 'front', 'full'});
if ischar(in.configs), in.configs = {in.configs}; end
in.rules = getfield_or(sopts, 'rules', struct());
in.cv = getfield_or(sopts, 'cv', []);
in.surfaceFile = char(getfield_or(sopts, 'surfaceFile', fullfile(rc.codeRoot, 'tests', 'results', 's6_surface.mat')));
in.search = getfield_or(sopts, 'search', struct());
in.direct = logical(getfield_or(sopts, 'direct', true));
in.refineCop = logical(getfield_or(sopts, 'refineCop', true));
in.surfaceFit = lower(char(getfield_or(sopts, 'surfaceFit', 'times')));
in.ctx = [];
if strcmp(in.mode, 'optimize')
    cx = getfield_or(sopts, 'ctx', 'FS2027_ctx_v2c');
    if isstruct(cx), in.ctx = cx;
    else
        fc = fullfile(rc.codeRoot, 'data', 'scoring', [char(cx) '.mat']);
        if ~isfile(fc), error('MRSolve:layoutMass:ctxMissing', 'Scoring context %s not found (%s).', char(cx), fc); end
        Lc = load(fc, 'ctx'); in.ctx = Lc.ctx;
    end
end
if ~isempty(in.cv) && ~(isstruct(in.cv) && isscalar(in.cv))
    error('MRSolve:layoutMass:cv', 'stageOpts.layoutMass.cv must be a struct (articulationMax_deg, plungeMax_mm, travel_mm).');
end
key = struct('mode', in.mode, 'configs', {in.configs}, 'rules', in.rules, 'cv', in.cv, 'search', in.search, 'direct', in.direct, ...
    'refineCop', in.refineCop, 'surfaceFit', in.surfaceFit);
if strcmp(in.mode, 'optimize')
    key.surface = struct('file', in.surfaceFile, 'md5', fileMd5(in.surfaceFile)); key.ctxHash = in.ctx.hash;
end
end

function g = gate(out)
T = out.rules; A = out.rulesAsDrawn;
bad = ~T.pass & ismember(T.kind, {'gate', 'pack'});
w = {};
for i = find(bad)'
    j = find(strcmp(A.check, T.check{i}), 1);
    asDrawn = ~isempty(j) && A.pass(j);
    w{end + 1} = sprintf('%s (%s): %.2f vs %s%s', T.check{i}, T.rule{i}, T.value(i), T.limit{i}, ...
        ternaryText(asDrawn, ' - passes as drawn, fails with the build tolerance', ' - fails as drawn')); %#ok<AGROW>
end
pass = ~any(bad);
hs = out.halfShaft; cv = hs.cvLimits;
% The gate judges the same rows the search does: hs.g = [articulation - limit; |plunge| - limit] PLUS the build
% tolerance (angle atan(4 / L), plunge 4 mm: ISO 13920 class B on both mounts, halfShaftSweep). Without the tolerance
% the gate could pass a pose the search had rejected (16 Nov 2026).
if isfield(hs, 'g') && ~isempty(hs.g)
    cvOk = all(hs.g <= 1e-6);
else
    cvOk = hs.maxArticulation_deg <= cv.articulationMax_deg && all(abs(hs.plungeRange_mm) <= cv.plungeMax_mm);
end
if ~cvOk
    pass = false;
    w{end + 1} = sprintf(['half shaft outside the CV limits over %s mm travel: articulation up to %.1f deg + %.2f tolerance ' ...
        '(limit %g, static plan %.1f, elevation %+.1f), plunge %s mm + %g tolerance (limit +/- %g)'], mat2str(cv.travel_mm), ...
        hs.maxArticulation_deg, getfield_or(hs, 'angleTolerance_deg', 0), cv.articulationMax_deg, hs.planAngle_deg, ...
        hs.elevationStatic_deg, mat2str(hs.plungeRange_mm, 3), getfield_or(hs, 'lengthTolerance_mm', 0), cv.plungeMax_mm);
end
w{end + 1} = sprintf('half-shaft articulation margin to the %g deg reported rating: %+.1f deg', cv.articulationReport_deg, ...
    cv.articulationReport_deg - hs.maxArticulation_deg);
if ~isempty(hs.staleHardpoint), w{end + 1} = hs.staleHardpoint; end
w = [w, cellfun(@(s) ['data needed: ', s], out.needs, 'UniformOutput', false)];
if pass
    msg = sprintf('frame rules and packaging pass with tolerance; mass %.1f kg, %.1f %% front (full aero)', ...
        out.mass(end).total_kg, 100 * out.mass(end).frontFraction);
else
    msg = sprintf('%d frame-rule / packaging row(s) fail with the build tolerance; half shafts %s the CV limits', nnz(bad), ...
        ternaryText(cvOk, 'inside', 'OUTSIDE'));
end
full = out.mass(strcmp({out.mass.config}, 'full'));
if isempty(full), full = out.mass(end); end
g = struct('pass', pass, 'message', msg, 'metrics', struct('nFail', nnz(bad), 'total_kg', full.total_kg, ...
    'frontFraction', full.frontFraction, 'cgHeight_m', full.cgHeight_m, 'halfShaftPlan_deg', hs.planAngle_deg, ...
    'halfShaftMaxArticulation_deg', hs.maxArticulation_deg, 'cvOk', cvOk), ...
    'warnings', {w});
end

function s = summary(out)
s = struct('specId', out.specId, 'mode', out.mode, 'stations', out.stations, 'mass', out.mass, ...
    'frame', out.frame, 'frameFE', out.frameFE, 'unsprung', out.unsprung, 'halfShaft', out.halfShaft, ...
    'nFail', nFail(out.rules), 'nFailAsDrawn', nFail(out.rulesAsDrawn), 'needs', {out.needs});
end

function h = fileMd5(f)
h = '';
if isfile(f)
    fid = fopen(f, 'r'); c = onCleanup(@() fclose(fid)); b = fread(fid, Inf, '*uint8');
    h = contentHash(b);
end
end

function t = ternaryText(c, a, b)
if c, t = a; else, t = b; end
end
