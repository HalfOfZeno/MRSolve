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
%   'optimize'            the station search (opt/optimizeFrameLayout extended with the engine / diff pose and the CV
%                         constraints) over a response surface rebuilt with fsScoreCar - Step 6 part 2, not yet wired:
%                         MRSolve:layoutMass:notImplemented.
%
% STAGE OPTIONS (all optional)
%   .mode      'evaluate' | 'optimize'
%   .configs   aero configurations to report (default {'none','front','full'}, aero/aeroConfig)
%   .rules     checkFrameRules options (default struct(): FS 2027 rules, design margins, ISO 13920 build tolerance)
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
if strcmp(in.mode, 'optimize')
    error('MRSolve:layoutMass:notImplemented', ['layoutMass mode ''optimize'' is Step 6 part 2 (station search over an ' ...
        'fsScoreCar response surface, engine / diff pose, CV constraints) - not wired yet. Use mode ''evaluate''.']);
end
B = frameBaseMR002E();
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
hs = halfShafts(car, B, S, cv);
needs = {['CV joint rating: the limits are TYPICAL published values (articulation <= ' sprintf('%g', cv.articulationMax_deg) ...
    ' deg, plunge +/- ' sprintf('%g', cv.plungeMax_mm) ' mm), not the chosen joint''s - ask the joint supplier for its rated angle and plunge']};
needs{end + 1} = 'intake and exhaust layout intent (restrictor / plenum / runners; header / collector / muffler route)';
needs{end + 1} = 'frame member logic for the beam FE (dedicated session, open question 3)';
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
rc.progress(1, sprintf('%d rule / packaging rows fail with tolerance (%d as drawn); half shaft up to %.1f deg (limit %g)', ...
    nFail(Rt.table), nFail(Ra.table), hs.maxArticulation_deg, cv.articulationMax_deg));
end

% ------------------------------------------------------------------------------------------------- helpers
function [v, src] = stationsOf(car, B)
% the spec's stations: car.chassis.stations (a later spec revision written by the optimize mode) or the CAD base, with
% the diff X read from the car's differential row (MR002E..G: 1712 mm, 162 mm behind the rear axle)
v = struct('dxD', 0, 'dzH', 0, 'dFH', 0, 'dMH', 0, 'lean', B.mh.lean, 'gE', 0, 'L', B.L0, 'dd', B.diff.x - B.L0);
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

function cv = cvLimits(car, given)
tr = [-25 25];
if isfield(car, 'design') && isfield(car.design, 'travelDesign_mm') && numel(car.design.travelDesign_mm) == 2
    tr = car.design.travelDesign_mm;
end
rep = 22;
if isfield(car, 'chassis') && isfield(car.chassis, 'cvMaxAngle_deg'), rep = car.chassis.cvMaxAngle_deg; end
cv = struct('articulationMax_deg', 12, 'articulationReport_deg', rep, 'plungeMax_mm', 12, 'travel_mm', tr, ...
    'source', ['typical published values (user decision 15 Nov 2026: 12 deg design, 22 deg reported): RCV Performance ' ...
    'FSAE axle kit ~12 deg; Design Judges FSAE axle guide ~12 deg for tripods; Taylor Race small tripod 22 deg at full ' ...
    'power (car.chassis.cvMaxAngle_deg); GKN motorsport plunging joints +/-8..20 mm']);
if isstruct(given)
    f = fieldnames(given);
    for k = 1:numel(f), cv.(f{k}) = given.(f{k}); end
end
end

function hs = halfShafts(car, B, S, cv)
% inboard joint at the diff output flange (CAD diff row: X, Z; flanges at +/- B.diff.half), outboard at the rear wheel
% centre (X = rear axle = wheelbase, Y = half the rear track, Z = the rear static radius); the wheel centre is swept in
% pure heave over cv.travel_mm
yW = 500 * car.geometry.trackRear_m; zW = 1000 * car.geometry.wheelRadius_m;
if isfield(car.geometry, 'hpRear') && isfield(car.geometry.hpRear, 'wheel')
    w = car.geometry.hpRear.wheel.center0; yW = abs(w(2)); zW = w(3);
end
pIn = [S.diff.x, B.diff.half, S.diff.z];
t = linspace(cv.travel_mm(1), cv.travel_mm(2), 21);
v = [S.L - pIn(1) + 0 * t; (yW - pIn(2)) + 0 * t; zW + t - pIn(3)];
len = sqrt(sum(v .^ 2, 1)); [~, i0] = min(abs(t));
art = acosd(abs(v(2, :)) ./ len);
hs = struct('inboard_mm', pIn, 'outboardStatic_mm', [S.L, yW, zW], 'travel_mm', t, ...
    'planAngle_deg', atand(abs(v(1, i0)) / abs(v(2, i0))), 'elevationStatic_deg', atand(v(3, i0) / abs(v(2, i0))), ...
    'articulation_deg', art, 'plunge_mm', len - len(i0), 'maxArticulation_deg', max(art), ...
    'plungeRange_mm', [min(len - len(i0)), max(len - len(i0))], 'length_mm', len(i0), ...
    'engineClear_mm', S.halfShaft.engineClear, 'diffBehindAxle_mm', S.diff.x - S.L, 'cvLimits', cv, ...
    'staleHardpoint', '');
if isfield(car.geometry, 'hpRear') && isfield(car.geometry.hpRear, 'driveshaft') && ...
        norm(car.geometry.hpRear.driveshaft.inboardPoint([1 3]) - pIn([1 3])) > 1
    hs.staleHardpoint = sprintf(['hpRear.driveshaft.inboardPoint %s is a stale placeholder (user, 15 Nov 2026: the CAD ' ...
        'diff row is the diff position); the corner stage (Step 7) derives it from the diff placement'], ...
        mat2str(car.geometry.hpRear.driveshaft.inboardPoint, 5));
end
end

function n = nFail(T)
n = nnz(~T.pass & ismember(T.kind, {'gate', 'pack'}));
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct();
def.name = 'layoutMass';
def.deps = {'fn:buildCar', 'fn:frameStations', 'fn:frameBaseMR002E', 'fn:checkFrameRules', 'fn:frameTorsionFE', ...
    'fn:massProperties', 'fn:unsprungModel', 'fn:aeroConfig', 'car', 'chassis', 'mass', 'rules', 'structure', 'util'};
def.needs = {};                                % Step 5 'car' stage: {'car'}
def.options = {'mode', 'configs', 'rules', 'cv'};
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
if ~isempty(in.cv) && ~(isstruct(in.cv) && isscalar(in.cv))
    error('MRSolve:layoutMass:cv', 'stageOpts.layoutMass.cv must be a struct (articulationMax_deg, plungeMax_mm, travel_mm).');
end
key = struct('mode', in.mode, 'configs', {in.configs}, 'rules', in.rules, 'cv', in.cv);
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
cvOk = hs.maxArticulation_deg <= cv.articulationMax_deg && all(abs(hs.plungeRange_mm) <= cv.plungeMax_mm);
if ~cvOk
    pass = false;
    w{end + 1} = sprintf(['half shaft outside the CV limits over %s mm travel: articulation up to %.1f deg (limit %g, ' ...
        'static plan %.1f, elevation %+.1f), plunge %s mm (limit +/- %g)'], mat2str(cv.travel_mm), hs.maxArticulation_deg, ...
        cv.articulationMax_deg, hs.planAngle_deg, hs.elevationStatic_deg, mat2str(hs.plungeRange_mm, 3), cv.plungeMax_mm);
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

function t = ternaryText(c, a, b)
if c, t = a; else, t = b; end
end
