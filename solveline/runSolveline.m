function [run, out] = runSolveline(specOrName, solvelineName, opts)
%RUNSOLVELINE Run one MRSolve solveline on a car spec, stage by stage, with a run record, a stage cache and gates.
%
%   run = runSolveline('MR002F', 'derive')                      every derive stage (errors at the first stub stage)
%   run = runSolveline('MR002F', 'derive', struct('stages', {{'score'}}, 'stageOpts', ...
%             struct('score', struct('fidelity', 'legacy', 'ctx', 'FS2027_ctx_v2_legacyFSG26'))))
%   [run, out] = runSolveline(specOrName, solvelineName, opts)
%
% Long runs do not belong in an interactive (MCP) call, which dies at ~60 s: submit them with submitJob and let the
% job-queue worker (mrsolveWorker) run them. runSolveline itself is what the worker calls.
%
% INPUTS
%   specOrName  car spec NAME ('MR002F': the file car/specs/MR002F.m, MRSolve Step 3) or a spec STRUCT with .id or
%               .header.id (tests, experiments). Spec hash = slHashFiles of the spec file (name) or contentHash of
%               the struct.
%   solvelineName  'derive' | 'evaluate' | 'export' | 'visualize' (or a solveline of opts.registry)
%   opts        struct, all optional (unknown fields are an ERROR):
%     .stages        cellstr: run only these stages of the solveline (default: all, in solveline order; the order
%                    of this list is ignored). The others are recorded as 'skipped'.
%     .stageOpts     struct of per-stage option structs, e.g. .score.fidelity. A stage name that is not in the
%                    solveline, or an option the stage does not declare, is an ERROR.
%     .root          run root: records in <root>/runs/<runId>/run.json, cache in <root>/runs/_cache (default slRoot())
%     .codeRoot      checkout whose code is hashed and asked for its git revision (default slRoot())
%     .runId         run id to use (the worker passes the job id). If <root>/runs/<runId>/run.json exists the run
%                    RESUMES it: attempt + 1, earlier attempt summarised in .attempts, finished stages come back from
%                    the cache (status 'cached').
%     .registry      stage registry function name (default 'solvelineStages')
%     .cache         'use' (default: read and write) | 'refresh' (recompute every selected stage, then write)
%     .stopOnGateFail  true (default): a failed gate ends the run with status 'gateFailed'
%     .requireGit    false (default): an unknown git revision is a run warning; true makes it an ERROR
%     .specDir       folder of named specs, relative to codeRoot (default 'car/specs')
%     .quiet         false (default): print one line per stage
%     .writeEvery_s  minimum seconds between progress writes of run.json (default 2; stage start / end always write)
%     worker-only (not accepted in a job file): .pool (parallel pool object or []), .cancelFile (path: the run stops
%     at the next stage boundary or rc.checkCancel once it exists), .beatFn (called with the record after each
%     write), .job (struct jobId, workerId, attempt)
%
% STAGE CONTRACT (solvelineStages rows; a row with an empty fn runs stageNotImplemented, which errors)
%   def = stageX()               definition: .name .deps (stageCache codeHash entries) and, optional, .needs (upstream
%                                stage names) .options (allowed stage option names) .inputs .gate .summary (handles).
%                                Any other field is an ERROR (MRSolve:stageDef) - in particular there is no 'version':
%                                the cache follows the code itself.
%   [in, key] = def.inputs(spec, up, sopts, rc)   default: in = struct('opts', sopts, 'up', up), key = sopts
%   out = stageX(spec, in, rc)   the work. rc: .runId .runDir .root .codeRoot .stage .pool .cancelFile and handles
%                                .progress(fraction, message) .checkCancel() .log(message) .warn(message)
%   g = def.gate(out)            .pass (logical) .message .metrics (struct) [.warnings]; default: pass
%   s = def.summary(out)         small JSON-safe struct written into run.json; a field .ctx {name, hash} also sets the
%                                run's .ctx
%   Cache key = stageCache('key', name, codeHash(stage file + deps), contentHash({spec hash, upstream cache keys, key})).
%
% OUTPUT
%   run   the run record as written to run.json (runRecordCreate lists its fields)
%   out   struct of the outputs of the stages that ran or came from the cache, one field per stage name
%
% ERRORS. A stage error is recorded in run.json (stage 'failed', run 'failed', .error) and then RETHROWN. A failed
% gate (status 'gateFailed') and a cancellation (status 'cancelled') are outcomes: they return normally.
if nargin < 2
    error('MRSolve:args', 'runSolveline(specOrName, solvelineName[, opts]): solvelineName is required (derive | evaluate | export | visualize).');
end
if nargin < 3 || isempty(opts), opts = struct(); end
if exist('contentHash', 'file') ~= 2
    error('MRSolve:missing', 'runSolveline needs util/contentHash.m (MRSolve Step 1) on the path.');
end
o = parseOpts(opts);
solvelineName = textArg(solvelineName, 'solvelineName');
rows = feval(o.registry, solvelineName);
names = {rows.name};
selected = selectStages(names, o.stages);
checkStageOptNames(o.stageOpts, names, solvelineName);
[spec, specWarn] = resolveSpec(specOrName, o);
tRun = tic;

% ------------------------------------------------------------------------------------------------- record
runsRoot = fullfile(o.root, 'runs');
cacheRoot = fullfile(runsRoot, '_cache');
runId = o.runId;
if isempty(runId)
    runId = slNewId();
    while isfolder(fullfile(runsRoot, runId)), pause(0.01); runId = slNewId(); end
end
runDir = fullfile(runsRoot, runId);
info = struct('codeRoot', o.codeRoot, 'opts', recordableOpts(o), 'job', o.job, 'pool', o.pool, 'requireGit', o.requireGit);
rec = runRecordCreate(runId, solvelineName, spec, rows, selected, info);
prevFile = fullfile(runDir, 'run.json');
if isfile(prevFile)
    prev = runRecordRead(prevFile);
    if ~strcmp(prev.solveline, solvelineName) || ~strcmp(prev.spec.id, spec.id)
        error('MRSolve:resume:mismatch', 'Run %s exists for %s / %s; cannot resume it as %s / %s.', runId, ...
            prev.spec.id, prev.solveline, spec.id, solvelineName);
    end
    rec.created = prev.created;
    rec.attempt = prev.attempt + 1;
    rec.attempts = [prev.attempts, {attemptSummary(prev)}];
    rec.warnings{end + 1} = sprintf('attempt %d resumes this run: attempt %d ended ''%s''%s', rec.attempt, ...
        prev.attempt, prev.status, lastStageText(prev));
end
rec.warnings = [rec.warnings, specWarn];
tLastWrite = -Inf;
iStage = 0;
writeRec(true);
% marks the record 'interrupted' if MATLAB leaves this function abnormally. The cleanup reads run.json back from disk
% (a local function, not a nested one): by the time an onCleanup destructor runs, MATLAB has already destroyed the
% exiting function's shared variables, so a nested handle that reads 'rec' fails. Every stage start / finish is a
% forced write, so the record on disk is current to the stage.
guard = onCleanup(@() markInterruptedOnExit(runDir, tRun)); %#ok<NASGU>
say('%s %s on %s (%d of %d stages selected), record %s', solvelineName, runId, spec.id, nnz(selected), numel(rows), prevFile);

% ------------------------------------------------------------------------------------------------- stages
out = struct();
stageKeys = struct();
final = 'done';
for i = 1:numel(rows)
    if ~selected(i), continue, end
    row = rows(i);
    iStage = i;
    if cancelRequested()
        markRest(i, 'cancelled');
        final = 'cancelled';
        say('cancelled before stage %s (%s)', row.name, o.cancelFile);
        break
    end
    [rec.stages(i).started, ~] = slNow();
    rec.stages(i).status = 'running';
    writeRec(true);
    t0 = tic;
    try
        if isempty(row.fn)
            stageNotImplemented(row, solvelineName);
        end
        def = stageDefinition(row);
        [up, upKeys] = upstream(def.needs, row.name);
        sopts = stageOptsFor(row.name, def.options);
        rc = makeRc(row.name);
        [in, key] = def.inputs(spec, up, sopts, rc);
        ih = contentHash(struct('spec', spec.hash, 'upstream', upKeys, 'stage', key));
        [ch, manifest] = stageCache('codeHash', row.fn, def.deps, o.codeRoot);
        ck = stageCache('key', row.name, ch, ih);
        rec.stages(i).inputsHash = ih;
        rec.stages(i).codeHash = ch;
        rec.stages(i).codeFiles = numel(manifest);
        rec.stages(i).cacheKey = ck;
        hit = false;
        if strcmp(o.cache, 'use')
            [hit, so, meta, file] = stageCache('get', cacheRoot, row.name, ck);
        end
        if hit
            rec.stages(i).cacheHit = true;
            rec.stages(i).cachedFrom = meta.runId;
            status = 'cached';
        else
            writeRec(true);
            say('stage %s: running (key %s)', row.name, ck);
            so = feval(row.fn, spec, in, rc);
            meta = struct('stage', row.name, 'key', ck, 'codeHash', ch, 'inputsHash', ih, 'runId', runId, ...
                'created', slNow(), 'wall_s', toc(t0), 'matlab', version());
            file = stageCache('put', cacheRoot, row.name, ck, so, meta);
            status = 'done';
        end
        rec.stages(i).outputsPath = relTo(file, o.root);
        % 15 Nov 2026 (dashboard M0): the stage's view payload beside its output (<key>.view.mat, same key, so a cache
        % hit already has it). A failed view is a warning, never a stage failure: RunStore rebuilds it from the output.
        [vfn, vSchema] = stageViews(row.name);
        if ~isempty(vfn)
            vf = viewFileFor(file);
            if ~isfile(vf) || viewIsStale(vf, vSchema)        % stale = written by an older view schema
                try
                    writeView(vf, vfn(so));
                catch vErr
                    rec.stages(i).warnings{end + 1} = sprintf('view not written (%s): %s', vErr.identifier, vErr.message);
                end
            end
        end
        g = normalizeGate(def.gate(so), row.name);
        rec.stages(i).gate = rmfield(g, 'warnings');
        rec.stages(i).warnings = [rec.stages(i).warnings, g.warnings];
        sm = def.summary(so);
        if ~isstruct(sm) || ~isscalar(sm)
            error('MRSolve:stageDef', 'Stage %s: summary must return a scalar struct.', row.name);
        end
        rec.stages(i).summary = sm;
        if isfield(sm, 'ctx') && isstruct(sm.ctx) && isfield(sm.ctx, 'name') && isfield(sm.ctx, 'hash')
            rec.ctx = struct('name', sm.ctx.name, 'hash', sm.ctx.hash);
        end
        out.(row.name) = so;
        stageKeys.(row.name) = ck;
        if ~g.pass
            status = 'gateFailed';
        end
        finishStage(i, status, t0);
        say('stage %s: %s in %.1f s - %s', row.name, status, rec.stages(i).wall_s, g.message);
        if ~g.pass
            final = 'gateFailed';
            if o.stopOnGateFail, break, end
        end
    catch ME
        if strcmp(ME.identifier, 'MRSolve:cancelled')
            finishStage(i, 'cancelled', t0);
            markRest(i + 1, 'cancelled');
            final = 'cancelled';
            say('stage %s: cancelled', row.name);
            break
        end
        rec.stages(i).error = struct('identifier', ME.identifier, 'message', ME.message);
        finishStage(i, 'failed', t0);
        rec.error = struct('identifier', ME.identifier, 'message', ME.message, 'stage', row.name, ...
            'report', getReport(ME, 'extended', 'hyperlinks', 'off'));
        finishRun('failed');
        say('stage %s: FAILED - %s', row.name, ME.message);
        rethrow(ME);
    end
end
finishRun(final);
run = rec;
say('%s %s: %s in %.1f s', solvelineName, runId, final, rec.wall_s);

% ================================================================================================= nested helpers
    function writeRec(force)
        [~, tNow] = slNow();
        if ~force && tNow - tLastWrite < o.writeEvery_s, return, end
        runRecordWrite(runDir, rec);
        tLastWrite = tNow;
        if ~isempty(o.beatFn), o.beatFn(rec); end
    end

    function finishStage(k, status, t0)
        rec.stages(k).status = status;
        [rec.stages(k).finished, ~] = slNow();
        rec.stages(k).wall_s = toc(t0);
        writeRec(true);
    end

    function finishRun(status)
        for k = 1:numel(rec.stages)
            if strcmp(rec.stages(k).status, 'pending'), rec.stages(k).status = 'notRun'; end
        end
        rec.status = status;
        [rec.finished, ~] = slNow();
        rec.wall_s = toc(tRun);
        writeRec(true);
    end

    function markRest(k0, status)
        for k = k0:numel(rec.stages)
            if rec.stages(k).selected && strcmp(rec.stages(k).status, 'pending'), rec.stages(k).status = status; end
        end
    end

    function tf = cancelRequested()
        tf = ~isempty(o.cancelFile) && isfile(o.cancelFile);
    end

    function rc = makeRc(stageName)
        rc = struct('runId', runId, 'runDir', runDir, 'root', o.root, 'codeRoot', o.codeRoot, 'stage', stageName, ...
            'pool', o.pool, 'cancelFile', o.cancelFile, 'progress', @progress, 'checkCancel', @checkCancel, ...
            'log', @logMsg, 'warn', @stageWarn);
    end

    function progress(fraction, message)
        if nargin < 2, message = ''; end
        if ~isnumeric(fraction) || ~isscalar(fraction) || fraction < 0 || fraction > 1
            error('MRSolve:progress', 'rc.progress(fraction, message): fraction must be a number in [0, 1].');
        end
        [t, ~] = slNow();
        rec.stages(iStage).progress = struct('fraction', fraction, 'message', char(message), 'time', t);
        writeRec(fraction >= 1);
    end

    function checkCancel()
        if cancelRequested()
            error('MRSolve:cancelled', 'Run %s cancelled at stage %s (cancel file %s).', runId, rec.stages(iStage).name, o.cancelFile);
        end
    end

    function logMsg(message)
        say('stage %s: %s', rec.stages(iStage).name, message);
    end

    function stageWarn(message)
        rec.stages(iStage).warnings{end + 1} = char(message);
        say('stage %s: WARNING %s', rec.stages(iStage).name, message);
        writeRec(false);
    end

    function say(fmt, varargin)
        if ~o.quiet, fprintf(['[MRSolve %s] ' fmt '\n'], runId, varargin{:}); end
    end

    function [up, upKeys] = upstream(needs, stageName)
        up = struct(); upKeys = struct();
        for k = 1:numel(needs)
            nk = needs{k};
            if ~isfield(out, nk)
                error('MRSolve:needs', ['Stage %s needs the output of stage %s, which this run did not produce ' ...
                    '(select it in opts.stages, or it failed / was not reached).'], stageName, nk);
            end
            up.(nk) = out.(nk);
            upKeys.(nk) = stageKeys.(nk);
        end
    end

    function s = stageOptsFor(stageName, allowed)
        s = struct();
        if isfield(o.stageOpts, stageName), s = o.stageOpts.(stageName); end
        if ~isstruct(s) || ~isscalar(s)
            error('MRSolve:stageOpts', 'opts.stageOpts.%s must be a scalar struct.', stageName);
        end
        bad = setdiff(fieldnames(s), allowed);
        if ~isempty(bad)
            error('MRSolve:stageOpts', 'Stage %s: unknown option(s) %s (declared: %s).', stageName, ...
                strjoin(bad, ', '), strjoin(allowed, ', '));
        end
    end
end

% ================================================================================================= local functions
function o = parseOpts(opts)
if ~isstruct(opts) || ~isscalar(opts), error('MRSolve:opts', 'runSolveline: opts must be a scalar struct.'); end
o = struct('stages', {{}}, 'stageOpts', struct(), 'root', slRoot(), 'codeRoot', slRoot(), 'runId', '', ...
    'registry', 'solvelineStages', 'cache', 'use', 'stopOnGateFail', true, 'requireGit', false, ...
    'specDir', fullfile('car', 'specs'), 'quiet', false, 'writeEvery_s', 2, ...
    'pool', [], 'cancelFile', '', 'beatFn', [], 'job', struct());
bad = setdiff(fieldnames(opts), fieldnames(o));
if ~isempty(bad)
    error('MRSolve:opts', 'runSolveline: unknown option(s) %s. Known: %s.', strjoin(bad, ', '), strjoin(fieldnames(o), ', '));
end
for f = fieldnames(opts)'
    o.(f{1}) = opts.(f{1});
end
if ischar(o.stages) || isstring(o.stages), o.stages = cellstr(o.stages); end
if ~iscellstr(o.stages), error('MRSolve:opts', 'opts.stages must be a cellstr of stage names.'); end
o.stages = reshape(o.stages, 1, []);
for f = {'root', 'codeRoot', 'runId', 'registry', 'cache', 'specDir', 'cancelFile'}
    o.(f{1}) = textArg(o.(f{1}), ['opts.' f{1}], true);
end
if ~any(strcmp(o.cache, {'use', 'refresh'})), error('MRSolve:opts', 'opts.cache must be ''use'' or ''refresh''.'); end
if ~isempty(o.runId) && isempty(regexp(o.runId, '^\d{8}T\d{6}_[0-9a-f]{6}$', 'once'))
    error('MRSolve:opts', 'opts.runId ''%s'' is not a slNewId id (yyyyMMddTHHmmss_xxxxxx).', o.runId);
end
if ~isstruct(o.stageOpts) || ~isscalar(o.stageOpts), error('MRSolve:opts', 'opts.stageOpts must be a scalar struct.'); end
if ~isempty(o.beatFn) && ~isa(o.beatFn, 'function_handle'), error('MRSolve:opts', 'opts.beatFn must be a function handle.'); end
if ~isempty(o.pool) && ~isa(o.pool, 'parallel.Pool'), error('MRSolve:opts', 'opts.pool must be a parallel pool or [].'); end
if ~isempty(o.pool) && ~isempty(getCurrentTaskSafe())
    error('MRSolve:opts', 'opts.pool was given inside a pool worker: nested pools are not allowed (run the job on the client).');
end
o.stopOnGateFail = logical(o.stopOnGateFail);
o.requireGit = logical(o.requireGit);
o.quiet = logical(o.quiet);
end

function t = getCurrentTaskSafe()
% getCurrentTask is Parallel Computing Toolbox; without the toolbox there is no pool worker either
if ~isempty(which('getCurrentTask'))
    t = getCurrentTask();
else
    t = [];
end
end

function s = textArg(s, what, allowEmpty)
if nargin < 3, allowEmpty = false; end
if isstring(s) && isscalar(s), s = char(s); end
if isempty(s) && allowEmpty, s = ''; return, end
if ~ischar(s) || isempty(s), error('MRSolve:args', '%s must be non-empty text.', what); end
end

function sel = selectStages(names, want)
if isempty(want)
    sel = true(size(names)); return
end
bad = setdiff(want, names);
if ~isempty(bad)
    error('MRSolve:stages', 'opts.stages: unknown stage(s) %s for this solveline (stages: %s).', strjoin(bad, ', '), strjoin(names, ', '));
end
sel = ismember(names, want);
end

function checkStageOptNames(stageOpts, names, which)
bad = setdiff(fieldnames(stageOpts), names);
if ~isempty(bad)
    error('MRSolve:stageOpts', 'opts.stageOpts names stage(s) %s that the %s solveline does not have (stages: %s).', ...
        strjoin(bad, ', '), which, strjoin(names, ', '));
end
end

function [spec, warn] = resolveSpec(x, o)
warn = {};
blank = struct('id', '', 'parent', '', 'reason', '', 'status', '');
if ischar(x) || (isstring(x) && isscalar(x))
    name = char(x);
    if isempty(regexp(name, '^[A-Za-z]\w*$', 'once'))
        error('MRSolve:spec', 'Spec name ''%s'' is not a valid spec id (letters, digits, underscores).', name);
    end
    file = fullfile(o.codeRoot, o.specDir, [name '.m']);
    if ~isfile(file)
        error('MRSolve:spec:notFound', 'Spec ''%s'' not found: %s (car specs are car/specs/<id>.m, MRSolve Step 3).', name, file);
    end
    header = blank; header.id = name;
    if exist('specHeader', 'file') == 2           % Step 3 plug-in: specHeader(name) -> {id, parent, reason, status}
        header = fillHeader(specHeader(name), blank);
    else
        warn{end + 1} = 'spec header not read: specHeader(name) is not on the path yet (Step 3); parent / reason / status left empty';
    end
    spec = struct('kind', 'name', 'id', name, 'hash', slHashFiles({file}, o.codeRoot), ...
        'file', relTo(file, o.codeRoot), 'header', header, 'value', []);
elseif isstruct(x) && isscalar(x)
    if isfield(x, 'header') && isstruct(x.header) && isfield(x.header, 'id')
        id = x.header.id;
    elseif isfield(x, 'id')
        id = x.id;
    else
        error('MRSolve:spec', 'A spec struct needs .header.id or .id.');
    end
    id = textArg(id, 'spec id');
    header = blank; header.id = id;
    if isfield(x, 'header'), header = fillHeader(x.header, header); end
    spec = struct('kind', 'struct', 'id', id, 'hash', contentHash(x), 'file', '', 'header', header, 'value', x);
else
    error('MRSolve:spec', 'specOrName must be a spec name (text) or a scalar spec struct.');
end
if isempty(regexp(spec.id, '^MR\d{3}[A-Z](_[a-z]+)?$', 'once'))
    warn{end + 1} = sprintf('spec id ''%s'' does not follow the car naming MR###<letter>[_<reason codes>]', spec.id);
end
end

function h = fillHeader(given, h)
if ~isstruct(given) || ~isscalar(given), error('MRSolve:spec', 'The spec header must be a scalar struct.'); end
for f = fieldnames(h)'
    if isfield(given, f{1})
        v = given.(f{1});
        if isstring(v), v = char(v); end
        if ~ischar(v), error('MRSolve:spec', 'spec header field %s must be text.', f{1}); end
        h.(f{1}) = v;
    end
end
end

function def = stageDefinition(row)
def = feval(row.fn);
if ~isstruct(def) || ~isscalar(def)
    error('MRSolve:stageDef', 'Stage %s: %s() must return its definition struct.', row.name, row.fn);
end
allowed = {'name', 'deps', 'needs', 'options', 'inputs', 'gate', 'summary'};
bad = setdiff(fieldnames(def), allowed);
if ~isempty(bad)
    error('MRSolve:stageDef', ['Stage %s: definition field(s) %s not allowed (allowed: %s). There is no version field: ' ...
        'the cache keys on the code itself.'], row.name, strjoin(bad, ', '), strjoin(allowed, ', '));
end
if ~isfield(def, 'name') || ~strcmp(def.name, row.name)
    error('MRSolve:stageDef', 'Stage %s: %s() returns name ''%s''.', row.name, row.fn, char(getfield_(def, 'name', '')));
end
if ~isfield(def, 'deps'), error('MRSolve:stageDef', 'Stage %s: definition must list deps (may be {}).', row.name); end
dflt = struct('needs', {{}}, 'options', {{}}, 'inputs', @defaultInputs, 'gate', @defaultGate, 'summary', @defaultSummary);
for f = fieldnames(dflt)'
    if ~isfield(def, f{1}) || isempty(def.(f{1})), def.(f{1}) = dflt.(f{1}); end
end
if ~iscellstr(def.needs) || ~iscellstr(def.options) || ~iscellstr(def.deps)
    error('MRSolve:stageDef', 'Stage %s: deps, needs and options must be cellstr.', row.name);
end
end

function v = getfield_(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end

function [in, key] = defaultInputs(spec, up, sopts, rc) %#ok<INUSL,INUSD>
in = struct('opts', sopts, 'up', up);
key = sopts;
end

function g = defaultGate(out) %#ok<INUSD>
g = struct('pass', true, 'message', 'no gate', 'metrics', struct());
end

function s = defaultSummary(out) %#ok<INUSD>
s = struct();
end

function g = normalizeGate(g, stageName)
if ~isstruct(g) || ~isscalar(g) || ~isfield(g, 'pass')
    error('MRSolve:gate', 'Stage %s: the gate must return a struct with .pass.', stageName);
end
if ~(islogical(g.pass) || isnumeric(g.pass)) || ~isscalar(g.pass)
    error('MRSolve:gate', 'Stage %s: gate .pass must be a logical scalar.', stageName);
end
g.pass = logical(g.pass);
if ~isfield(g, 'message'), g.message = ''; end
if ~isfield(g, 'metrics'), g.metrics = struct(); end
if ~isfield(g, 'warnings'), g.warnings = {}; end
if ischar(g.warnings), g.warnings = {g.warnings}; end
g.warnings = reshape(g.warnings, 1, []);
extra = setdiff(fieldnames(g), {'pass', 'message', 'metrics', 'warnings'});
if ~isempty(extra), g = rmfield(g, extra); end
g = orderfields(g, {'pass', 'message', 'metrics', 'warnings'});
end

function r = relTo(file, root)
f = strrep(file, '\', '/'); b = strrep(root, '\', '/');
if ~endsWith(b, '/'), b = [b '/']; end
if startsWith(lower(f), lower(b)), r = f(numel(b) + 1:end); else, r = f; end
end

function s = attemptSummary(prev)
last = '';
k = find(ismember({prev.stages.status}, {'running', 'interrupted', 'failed', 'cancelled', 'gateFailed'}), 1, 'last');
if ~isempty(k), last = prev.stages(k).name; end
s = struct('attempt', prev.attempt, 'status', prev.status, 'started', prev.started, 'finished', prev.finished, ...
    'lastStage', last, 'workerId', prev.job.workerId, 'error', prev.error.message);
end

function t = lastStageText(prev)
s = attemptSummary(prev);
if isempty(s.lastStage), t = ''; else, t = sprintf(' at stage %s', s.lastStage); end
end

function r = recordableOpts(o)
% the options as they go into run.json: worker handles dropped, large values summarised
r = struct('stages', {o.stages}, 'stageOpts', jsonSafeSummary(o.stageOpts, 0), 'root', o.root, 'codeRoot', o.codeRoot, ...
    'registry', o.registry, 'cache', o.cache, 'stopOnGateFail', o.stopOnGateFail, 'requireGit', o.requireGit, ...
    'specDir', o.specDir, 'cancelFile', o.cancelFile, 'pool', ~isempty(o.pool));
end

function y = jsonSafeSummary(x, depth)
% JSON-safe copy of an option value: small values as they are; big arrays, deep structs, objects summarised.
% A struct with .name and .hash (a scoring context) is recorded as {name, hash} only.
if depth > 6
    y = sprintf('<%s, nested too deep to record>', class(x)); return
end
if isstruct(x) && isscalar(x)
    if isfield(x, 'name') && isfield(x, 'hash') && ischar(x.hash)
        y = struct('name', x.name, 'hash', x.hash, 'recorded', 'name and hash only'); return
    end
    y = struct();
    for f = fieldnames(x)'
        y.(f{1}) = jsonSafeSummary(x.(f{1}), depth + 1);
    end
elseif ischar(x)
    if numel(x) <= 512, y = x; else, y = [x(1:512) '...<truncated>']; end
elseif isstring(x)
    y = jsonSafeSummary(cellstr(x), depth);
elseif (isnumeric(x) || islogical(x)) && isreal(x)
    if numel(x) <= 64, y = x; else, y = sprintf('<%s %s>', class(x), mat2str(size(x))); end
elseif iscell(x) && numel(x) <= 64
    y = cell(size(x));
    for k = 1:numel(x), y{k} = jsonSafeSummary(x{k}, depth + 1); end
elseif isa(x, 'function_handle')
    y = func2str(x);
else
    y = sprintf('<%s %s>', class(x), mat2str(size(x)));
end
end

function markInterruptedOnExit(runDir, tRun)
% onCleanup target of runSolveline: a run still 'running' on disk when the function exits did not finish normally
% (Ctrl+C, an error outside a stage, a cancelled pool worker). Never throws: a destructor must not.
try
    f = fullfile(runDir, 'run.json');
    if ~isfile(f), return, end
    rec = runRecordRead(f);
    if ~strcmp(rec.status, 'running'), return, end
    for k = 1:numel(rec.stages)
        if strcmp(rec.stages(k).status, 'running')
            rec.stages(k).status = 'interrupted';
            [rec.stages(k).finished, ~] = slNow();
        end
    end
    rec.status = 'interrupted';
    [rec.finished, ~] = slNow();
    rec.wall_s = toc(tRun);
    runRecordWrite(runDir, rec);
catch err
    warning('MRSolve:onExit', 'Could not mark run %s interrupted: %s', runDir, err.message);
end
end

function f = viewFileFor(outFile)
% <cacheRoot>/<stage>/<key>.mat -> <key>.view.mat (RunStore reads the same convention)
[d, n] = fileparts(outFile);
f = fullfile(d, [n '.view.mat']);
end

function writeView(f, V)
% atomic: a temp file renamed into place, so a reader never sees half a view
if ~isstruct(V) || ~isscalar(V) || ~isfield(V, 'schema')
    error('MRSolve:view', 'A view must be a scalar struct with a .schema field.');
end
tmp = [f '.tmp.mat'];
save(tmp, 'V', '-v7');
movefile(tmp, f, 'f');
end

function tf = viewIsStale(f, schema)
% true when the stored view has an older V.schema than the view code's current one (or cannot be read)
try
    L = load(f, 'V'); tf = ~isfield(L.V, 'schema') || L.V.schema < schema;
catch
    tf = true;
end
end
