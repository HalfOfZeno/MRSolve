function out = stageCornersPack(spec, in, rc)
%STAGECORNERSPACK Stage 'Corners pack record' (20 Nov 2026): IMPORTS the solved corners of a car (hardpoints, rocker /
% pushrod / damper actuation, their metrics and clearance checks) into a run record for the dashboard page pageCorners.
% It never solves a corner: every number is read from the files the corner runs and their check job left behind.
%
%   def = stageCornersPack()               stage definition
%   out = stageCornersPack(spec, in, rc)   run it
%
% READS (stage options; defaults are the F04G + R05B shadow locations)
%   .hpFile        hp_F04G_R05B.mat: hpFront / hpRear (hardpoints as the corners stage returns them, left side), points
%                  (moved actuation points, old and new), axes (rocker axes), check (.front / .rear clearance check on
%                  the real frame tubes, .frontMetrics / .rearMetrics actuation metrics, .frontLinks / .rearLinks), runs
%   .verifyFile    verify.mat: resF / resR (the two corner runs: gate, solve, report.metrics, direct score) and VV
%                  (.front / .rear .old = the previous corners checked on the same rows)            ('' = skip)
%   .skeletonFile  the skeleton export CSV: every hardpoint on both sides (POINT rows), the links and the frame
%   .docFile       the actuation note (markdown; its tables are carried word for word)             ('' = skip)
%   The stage outputs of the two corner runs (run.json -> outputsPath, named in verify.mat) are read for the rear half
%   shaft over the wheel travel (out.cv) and the frame-rule re-check at the solved stations (out.recheck), when the files
%   are still in the stage cache.
% OUTPUT out: .specId .specHash .label .files .runs .axle (1 x 2: front, rear) .moved .axes .skeleton .cv .recheck
%   .docs .crossCheck
if nargin == 0, out = definition(); return, end
rc.progress(0, 'reading the corner records');
A = load(in.files.hp);
for f = {'hpFront', 'hpRear', 'check'}
    if ~isfield(A, f{1}), error('MRSolve:cornersPack:record', 'Corner record %s has no variable %s.', in.files.hp, f{1}); end
end
V = struct(); if ~isempty(in.files.verify), V = load(in.files.verify); end
S = slSkeletonRead(in.files.skeleton);
ax = {'front', 'rear'}; hpv = {'hpFront', 'hpRear'}; rv = {'resF', 'resR'};
axle = struct('name', {}, 'label', {}, 'hp', {}, 'clear', {}, 'clearOld', {}, 'points', {}, 'actuation', {}, 'links', {}, 'run', {}, 'metrics', {});
cvFile = ''; cv = []; recheck = table(); recheckSource = '';
for a = 1:2
    c = A.check.(ax{a}); pts = struct(); if isfield(c, 'points'), pts = c.points; c = rmfield(c, 'points'); end
    old = struct();
    if isfield(V, 'VV') && isfield(V.VV, ax{a}) && isfield(V.VV.(ax{a}), 'old')
        old = V.VV.(ax{a}).old; old = rmfield(old, intersect(fieldnames(old), {'points', 'd'}));
    end
    run = struct('runId', '', 'status', '', 'gateMessage', '', 'time_s', NaN, 'solveFeasible', NaN, 'solveGMax', NaN, ...
        'directCtx', '', 'directUncapped', NaN, 'directCapped', NaN, 'beforeUncapped', NaN, 'beforeCapped', NaN, 'outputsPath', '');
    met = struct();
    if isfield(V, rv{a})
        r = V.(rv{a});
        run.runId = r.runId; run.status = r.status; run.gateMessage = r.gate.message; run.time_s = r.time_s;
        run.solveFeasible = double(r.solve.feasible); run.solveGMax = r.solve.gMax; run.outputsPath = r.outputsPath;
        d = r.direct; run.directCtx = d.ctx; run.directUncapped = d.uncapped; run.directCapped = d.capped;
        if isfield(d, 'before'), run.beforeUncapped = d.before.uncapped; run.beforeCapped = d.before.capped; end
        met = r.report.metrics;
        f = fullfile(rc.codeRoot, r.outputsPath);
        if a == 2 && isfile(f)                   % the rear run carries both final axles: half shaft and the rule re-check
            Lc = load(f, 'out'); cvFile = r.outputsPath;
            if isfield(Lc.out, 'cv'), cv = Lc.out.cv; end
            if isfield(Lc.out, 'recheck') && isfield(Lc.out.recheck, 'rules') && istable(Lc.out.recheck.rules)
                recheck = Lc.out.recheck.rules; recheckSource = sprintf('%s (out.recheck.rules, run %s)', r.outputsPath, r.runId);
            end
        end
    elseif isfield(A, 'runs')
        k = fieldnames(A.runs); k = k(strcmp(k, c.label)); if ~isempty(k), run.runId = A.runs.(k{1}); end
    end
    axle(a) = struct('name', ax{a}, 'label', c.label, 'hp', A.(hpv{a}), 'clear', c, 'clearOld', old, 'points', pts, ...
        'actuation', A.check.([ax{a} 'Metrics']), 'links', A.check.([ax{a} 'Links']), 'run', run, 'metrics', met);
    rc.progress(0.4 * a, ax{a});
end

% the moved actuation points and rocker axes (tables of the record), and a cross-check against the skeleton
moved = struct('name', {}, 'old', {}, 'new', {}, 'moved_mm', {}); cc = struct('check', {}, 'value', {}, 'unit', {}, 'ok', {});
if isfield(A, 'points')
    T = A.points; vn = T.Properties.VariableNames; pn = {S.point.name}; dmax = 0; nc = 0;
    for k = 1:height(T)
        moved(k) = struct('name', T.name{k}, 'old', T.(vn{2})(k, :), 'new', T.(vn{3})(k, :), 'moved_mm', T.moved_mm(k));
        i = find(strcmp(pn, [T.name{k} '_L']), 1);
        if ~isempty(i), dmax = max(dmax, max(abs(S.point(i).xyz - moved(k).new))); nc = nc + 1; end
    end
    cc(end + 1) = struct('check', sprintf('actuation points of the corner record against the skeleton POINT rows (%d points, left side)', nc), ...
        'value', dmax, 'unit', 'mm', 'ok', nc > 0 && dmax < 1e-3);
    movedCols = vn(2:3);
else
    movedCols = {'old', 'new'};
end
rax = struct('pivot', {}, 'axis_old', {}, 'axis_new', {}, 'halfSpan_old', {}, 'halfSpan_new', {});
if isfield(A, 'axes')
    T = A.axes;
    for k = 1:height(T)
        rax(k) = struct('pivot', T.pivot{k}, 'axis_old', T.axis_old(k, :), 'axis_new', T.axis_new(k, :), ...
            'halfSpan_old', T.halfSpan_old(k), 'halfSpan_new', T.halfSpan_new(k));
    end
end
docs = struct('doc', {}, 'section', {}, 'sub', {}, 'columns', {}, 'rows', {});
if ~isempty(in.files.doc)
    M = slMdRead(in.files.doc); [~, nm, ex] = fileparts(in.files.doc);
    for k = 1:numel(M.tables)
        docs(end + 1) = struct('doc', [nm ex], 'section', M.tables(k).section, 'sub', M.tables(k).sub, ...
            'columns', {M.tables(k).columns}, 'rows', {M.tables(k).rows}); %#ok<AGROW>
    end
end

out = struct();
out.specId = spec.id; out.specHash = spec.hash;
out.label = sprintf('%s + %s', axle(1).label, axle(2).label);
out.files = structfun(@(f) relName(f, rc.codeRoot), in.files, 'UniformOutput', false);
out.files.cv = cvFile;
out.runs = struct(); if isfield(A, 'runs'), out.runs = A.runs; end
out.axle = axle;
out.moved = moved; out.movedCols = movedCols; out.axes = rax;
out.skeleton = S;
out.cv = cv; out.recheck = recheck; out.recheckSource = recheckSource;
out.docs = docs;
out.crossCheck = cc;
rc.progress(1, 'done');
end

% ------------------------------------------------------------------------------------------------- definition
function def = definition()
def = struct();
def.name = 'cornersPack';
def.deps = {'fn:slSkeletonRead', 'fn:slMdRead'};
def.needs = {};
def.options = {'hpFile', 'verifyFile', 'skeletonFile', 'docFile'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
c = fullfile(rc.codeRoot, 'runs', '_dev', 'cadpack');
f = struct('hp', opt(sopts, 'hpFile', fullfile(c, 'actuation', 'hp_F04G_R05B.mat')), ...
    'verify', opt(sopts, 'verifyFile', fullfile(c, 'actuation', 'verify.mat')), ...
    'skeleton', opt(sopts, 'skeletonFile', fullfile(c, 'frame', 'MR003_frame_r6p2_skeleton.csv')), ...
    'doc', opt(sopts, 'docFile', fullfile(c, 'actuation', 'actuation_F04G_R05B.md')));
need = struct2cell(f)'; need = need(~cellfun(@isempty, need));
for k = 1:numel(need)
    if ~isfile(need{k}), error('MRSolve:cornersPack:file', 'Input file not found: %s', need{k}); end
end
in = struct('files', f);
key = struct('files', slHashFiles(need, rc.codeRoot));
end

function g = gate(out)
% an import: pass = the record was read whole and its points agree with the skeleton; the corners' own verdict
% (feasible on every row of the check) is quoted in the message
ok = isempty(out.crossCheck) || all([out.crossCheck.ok]);
p = cell(1, numel(out.axle));
for a = 1:numel(out.axle)
    c = out.axle(a).clear;
    p{a} = sprintf('%s %s: feasible %d on %d rows (worst %.1g, %s)', out.axle(a).name, out.axle(a).label, c.feasible, c.nRows, c.gMax, c.worstRow);
end
w = {}; for a = 1:numel(out.axle), if ~out.axle(a).clear.feasible, w{end + 1} = sprintf('%s corner %s is not feasible on its check rows', out.axle(a).name, out.axle(a).label); end, end %#ok<AGROW>
g = struct('pass', ok, 'message', ['corners imported: ' strjoin(p, '; ')], 'metrics', struct('nAxles', numel(out.axle)), 'warnings', {w});
end

function s = summary(out)
s = struct('specId', out.specId, 'corners', out.label, ...
    'frontMotionRatio', out.axle(1).actuation.motionRatio, 'rearMotionRatio', out.axle(2).actuation.motionRatio, ...
    'frontFeasible', logical(out.axle(1).clear.feasible), 'rearFeasible', logical(out.axle(2).clear.feasible), ...
    'frontRun', out.axle(1).run.runId, 'rearRun', out.axle(2).run.runId);
end

function v = opt(s, f, d), if isfield(s, f), v = char(s.(f)); else, v = d; end, end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
