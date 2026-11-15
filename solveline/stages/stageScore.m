function out = stageScore(spec, in, rc)
%STAGESCORE Derive stage 8 'Score': FS 2027 dynamic-event points of the spec's car, buildCar -> fsScoreCar.
%
%   def = stageScore()                    stage definition (runSolveline reads it; see DEFINITION below)
%   out = stageScore(spec, in, rc)        run the stage (called by runSolveline, not by hand)
%
% STEP 4 SCOPE. The stage builds its own car and loads its own context: until the 'car' and 'context' stages exist
% (provisional Step 5) there is no upstream output to take them from. When they land, needs becomes
% {'car', 'context'} and the two marked lines below read in.up.car / in.up.context instead - the cache key then
% follows from their cache keys and nothing else changes for callers.
%
% INPUTS
%   spec   resolved spec (runSolveline): spec.kind must be 'name' (buildCar takes a spec NAME, Step 3 interface
%          buildCar('MR002F') -> car); a spec struct is an ERROR (MRSolve:score:spec) - it would be scored as the
%          named file while the struct says something else.
%   stage options (opts.stageOpts.score), all optional:
%     .fidelity  'qss' (default) | 'legacy' | 'qss-fine' | '7dof' - passed to fsScoreCar (it errors on the last two
%                until they exist). 'legacy' + the legacy context reproduces tests/baseline/MR002F_score.mat.
%     .ctx       context NAME (default 'FS2027_ctx_v2c': the car's own CoP, L-S5-aeroCop, and the 7-speed grip
%                calibration curve, L-S6-vcCurve; 'FS2027_ctx_v2b' = one calibration speed; 'FS2027_ctx_v2' scores at
%                the static weight fraction), loaded from <codeRoot>/data/scoring/<name>.mat (variable
%                ctx, written by saveScoringContext), or a context STRUCT (in-session runs only: a job file holds
%                text). The seal is checked here (scoringContextHash(ctx) == ctx.hash), so the cache key can trust
%                ctx.hash. 'FS2027_ctx_v2_legacyFSG26' is the legacy-Tmin context of the baseline.
%     .fsOpts    struct passed to fsScoreCar as its opts (.verifyCtx, .barBox, .efficiency); default struct()
%
% CACHE KEY inputs: spec hash (added by runSolveline), ctx.name, ctx.hash, fidelity, fsOpts.
% CODE HASH: this file + fsScoreCar + buildCar + every library folder the car build and the lap sim reach (whole
% folders on purpose: an over-approximation costs a re-score, an omission would let a stale score through).
%
% OUTPUT out (units: points, s)
%   .specId .specHash .carHash (S.carHash: content hash of the built car without .derived)
%   .ctx {name, hash}  .fidelity
%   .S        the full fsScoreCar result (see fsScoreCar's header)
%   .timing   .buildCar_s .fsScoreCar_s
%
% GATE (plan: "sigma recorded"): pass when the uncapped total and all four event points are finite. Step 4 scores one
% deterministic car, so sigma is reported as NaN with N seeds = 1 and a warning; the gate becomes "sigma recorded"
% when the corner solve supplies N seeds. Bound-active anti-roll bars (decision D4) are a warning, not a gate fail.
if nargin == 0
    out = definition(); return
end
rc.checkCancel();
rc.progress(0, sprintf('buildCar(''%s'')', spec.id));
t0 = tic;
car = buildCar(spec.id);                       % Step 5: car = in.up.car
tCar = toc(t0);
if ~isstruct(car) || ~isscalar(car)
    error('MRSolve:score:car', 'buildCar(''%s'') did not return a scalar car struct.', spec.id);
end
rc.progress(0.05, sprintf('car built in %.1f s; fsScoreCar(''%s'') against %s', tCar, in.fidelity, in.ctx.name));
rc.checkCancel();
S = fsScoreCar(car, in.ctx, in.fidelity, in.fsOpts);
out = struct();
out.specId = spec.id;
out.specHash = spec.hash;
out.carHash = S.carHash;
out.ctx = struct('name', in.ctx.name, 'hash', in.ctx.hash);
out.fidelity = in.fidelity;
out.S = S;
out.timing = struct('buildCar_s', tCar, 'fsScoreCar_s', S.timing.total_s);
rc.progress(1, sprintf('%.4f pts uncapped (%s)', S.pointsUncapped.total, in.fidelity));
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct();
def.name = 'score';
def.deps = {'fn:fsScoreCar', 'fn:buildCar', 'fn:contentHash', ...
    'aero', 'brakes', 'car', 'chassis', 'kinematics', 'lapsim', 'mass', 'opt', 'powertrain', 'rules', ...
    'scoring', 'steering', 'structure', 'sweep', 'tires', 'track', 'util', 'vd'};
def.needs = {};                                % Step 5: {'car', 'context'}
def.options = {'fidelity', 'ctx', 'fsOpts'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL> (up: no upstream stage in Step 4)
if ~strcmp(spec.kind, 'name')
    error('MRSolve:score:spec', ['Stage score needs a spec NAME (buildCar(''%s'') builds from car/specs/<id>.m); ' ...
        'a spec struct cannot be scored until buildCar accepts one.'], spec.id);
end
if exist('buildCar', 'file') ~= 2
    error('MRSolve:score:noBuildCar', 'Stage score needs buildCar (MRSolve Step 3) on the path: buildCar(''%s'') -> car.', spec.id);
end
fidelity = 'qss';
if isfield(sopts, 'fidelity'), fidelity = sopts.fidelity; end
if ~(ischar(fidelity) || (isstring(fidelity) && isscalar(fidelity)))
    error('MRSolve:score:fidelity', 'stageOpts.score.fidelity must be text (legacy | qss | qss-fine | 7dof).');
end
fidelity = lower(char(fidelity));
fsOpts = struct();
if isfield(sopts, 'fsOpts'), fsOpts = sopts.fsOpts; end
if ~isstruct(fsOpts) || ~isscalar(fsOpts)
    error('MRSolve:score:fsOpts', 'stageOpts.score.fsOpts must be a scalar struct (fsScoreCar opts).');
end
ctxIn = 'FS2027_ctx_v2c';                        % the car's own CoP (L-S5-aeroCop) + the calibration curve (L-S6-vcCurve)
if isfield(sopts, 'ctx'), ctxIn = sopts.ctx; end
ctx = resolveCtx(ctxIn, rc.codeRoot);             % Step 5: ctx = up.context
in = struct('ctx', ctx, 'fidelity', fidelity, 'fsOpts', fsOpts);
key = struct('ctxName', ctx.name, 'ctxHash', ctx.hash, 'fidelity', fidelity, 'fsOpts', fsOpts);
end

function ctx = resolveCtx(c, codeRoot)
if isstruct(c)
    ctx = c;
elseif ischar(c) || (isstring(c) && isscalar(c))
    name = char(c);
    file = fullfile(codeRoot, 'data', 'scoring', [name '.mat']);
    if ~isfile(file)
        error('MRSolve:score:ctxMissing', ['Scoring context ''%s'' not found (%s). Build and save it once, e.g. ' ...
            'saveScoringContext(buildScoringContext(struct(''TminSource'', ''legacy-FSG26-scaled''))) for ' ...
            'FS2027_ctx_v2_legacyFSG26.'], name, file);
    end
    L = load(file, 'ctx');
    if ~isfield(L, 'ctx')
        error('MRSolve:score:ctxMissing', '%s holds no variable ctx.', file);
    end
    ctx = L.ctx;
else
    error('MRSolve:score:ctx', 'stageOpts.score.ctx must be a context name or a context struct.');
end
if ~isstruct(ctx) || ~isfield(ctx, 'hash') || ~isfield(ctx, 'name')
    error('MRSolve:score:ctx', 'The scoring context must be a buildScoringContext output (fields name, hash).');
end
h = scoringContextHash(ctx);
if ~strcmp(h, ctx.hash)
    error('MRSolve:score:ctxHash', 'Scoring context %s: ctx.hash %s does not match its content (%s). Rebuild it.', ctx.name, ctx.hash, h);
end
end

function g = gate(out)
S = out.S;
tot = S.pointsUncapped.total;
per = S.pointsUncapped.perEvent;
pass = isscalar(tot) && isfinite(tot) && numel(per) == 4 && all(isfinite(per));
if pass
    msg = sprintf('scored: %.4f pts uncapped, %.4f capped (%s, %s); sigma not available (1 seed)', ...
        tot, S.pointsCapped.total, out.fidelity, out.ctx.name);
else
    msg = sprintf('non-finite score: total %s, per event %s', mat2str(tot), mat2str(per));
end
w = {'sigma not recorded: one deterministic score (N seeds = 1); mean +/- sigma arrives with the corner solve''s N seeds'};
if S.boundActive
    w{end + 1} = sprintf('anti-roll bars %s N m/deg sit on a bound of the bar box %s (decision D4: the optimum may lie outside it)', ...
        mat2str(S.bars), mat2str(S.barBox));
end
g = struct('pass', pass, 'message', msg, ...
    'metrics', struct('pointsUncapped', tot, 'pointsCapped', S.pointsCapped.total, 'sigma', NaN, 'nSeeds', 1), ...
    'warnings', {w});
end

function s = summary(out)
S = out.S;
s = struct();
s.ctx = out.ctx;
s.fidelity = out.fidelity;
s.specId = out.specId;
s.carHash = out.carHash;
s.eventNames = S.eventNames;
s.pointsUncapped = struct('total', S.pointsUncapped.total, 'perEvent', S.pointsUncapped.perEvent);
s.pointsCapped = struct('total', S.pointsCapped.total, 'perEvent', S.pointsCapped.perEvent, ...
    'totalWithEfficiency', S.pointsCapped.totalWithEfficiency);
s.times_s = S.times;
s.Tmin_s = S.Tmin;
s.bars_NmPerDeg = S.bars;
s.boundActive = S.boundActive;
s.scorerWarnings = S.warnings;
s.timing = out.timing;
end
