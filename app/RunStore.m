classdef RunStore < handle
%RUNSTORE The only reader of MRSolve run records for the dashboard (Visualize solveline, milestone M0). Read-only.
% (15 Nov 2026; replaces the 8 Nov draft, which assumed a pre-Step-4 layout.)
%
% LAYOUT it reads (written by runSolveline / submitJob / mrsolveWorker, MRSolve Step 4):
%   <root>/runs/<runId>/run.json                 run record, schema 'MRSolve.run/1' (runRecordRead validates it)
%   <root>/runs/_cache/<stage>/<key>.mat          stage output (variables out, meta); run.json stages(k).outputsPath
%                                                 holds this path relative to <root>
%   <root>/runs/_cache/<stage>/<key>.view.mat     the stage's view payload V (stageViews), written by runSolveline next
%                                                 to the output it was made from (same key: a cache hit has its view)
%   <root>/jobs/{queue,running,done,failed,cancelled}/<jobId>.job.json, <root>/jobs/workers/<id>.heartbeat.json
%
% CONTRACT
%   S = RunStore()                    root = suiteRoot() (the checkout's runs/ and jobs/)
%   S = RunStore(root)                any run root (tests: a temporary folder)
%   T = S.list()                      one row per run, newest first; only run.json files are read (never a .mat):
%                                     runId solveline status specId specHash ctxName ctxHash created finished wall_s
%                                     nDone nStages fidelity pointsUncapped pointsCapped gatePass dirty gitRev
%   R = S.run(id)                     the run record (runRecordRead: normalised and schema-checked)
%   [out, st] = S.output(id, stage)   the stage's cached output; st 'ok' | 'not-run' | 'missing' | 'unreadable' |
%                                     <the stage's own status when it did not finish>
%   [V, st] = S.view(id, stage)       the stage's view payload. Preferred: the .view.mat beside the output; a run made
%                                     before views existed, or whose view file has an older V.schema than stageViews'
%                                     current one, gets V built in memory from the output by stageViews (the
%                                     same function the solveline uses: a pure reshaping, never a solve). [] + st when
%                                     there is no output or no view function for the stage ('no-view')
%   Q = S.jobs()                      .queue .running .done .failed .cancelled (structs: jobId runId specId solveline
%                                     submitted state) and .workers (heartbeats)
%   k = S.stamp(id)                   change token of run.json (bytes + modified time): pages re-render on change
%
% Everything is memoised per file by (bytes, modified time); a changed file is re-read. Nothing is ever written.
properties (SetAccess = private)
    root            % run root: holds runs/ and jobs/
end
properties (Access = private)
    memo            % containers.Map: file path -> struct(stamp, data); built per instance (a default would be shared)
end
properties (Constant)
    RUN_SCHEMA = 'MRSolve.run/1'
end

methods
    function S = RunStore(root)
        if nargin < 1 || isempty(root), root = suiteRoot(); end
        S.root = char(root);
        S.memo = containers.Map('KeyType', 'char', 'ValueType', 'any');
    end

    function T = list(S)
        d = dir(fullfile(S.root, 'runs', '*', 'run.json'));
        d = d(~strcmp({d.folder}, fullfile(S.root, 'runs', '_cache')));
        rows = cell(numel(d), 1);
        for k = 1:numel(d)
            try
                R = S.cached(fullfile(d(k).folder, d(k).name), @(p) runRecordRead(p));
                rows{k} = summaryRow(R);
            catch err
                [~, id] = fileparts(d(k).folder);
                rows{k} = brokenRow(id, err.message);
            end
        end
        rows = rows(~cellfun(@isempty, rows));
        if isempty(rows), T = emptyList(); return, end
        T = struct2table(vertcat(rows{:}), 'AsArray', true);
        [~, i] = sort(string(T.created) + string(T.runId), 'descend'); T = T(i, :);   % ISO times sort as text
    end

    function R = run(S, id)
        f = fullfile(S.root, 'runs', char(id), 'run.json');
        if ~isfile(f), error('RunStore:noRun', 'No run record %s.', f); end
        R = S.cached(f, @(p) runRecordRead(p));
    end

    function [out, status] = output(S, id, stageName)
        out = []; [st, status] = S.stageEntry(id, stageName);
        if isempty(st), return, end
        f = fullfile(S.root, st.outputsPath);
        if ~isfile(f), status = 'missing'; return, end
        try
            L = S.cached(f, @(p) load(p, 'out'));
            out = L.out; status = 'ok';
        catch
            status = 'unreadable';
        end
    end

    function [V, status] = view(S, id, stageName)
        V = []; [st, status] = S.stageEntry(id, stageName);
        if isempty(st), return, end
        fv = viewPath(fullfile(S.root, st.outputsPath));
        [fn, schema] = stageViews(stageName);
        if isfile(fv)
            try
                L = S.cached(fv, @(p) load(p, 'V'));
                if isfield(L.V, 'schema') && L.V.schema >= schema, V = L.V; status = 'ok'; return, end
                % an older view schema: the view code changed since the file was written - rebuild it below
            catch
                % a damaged view file: rebuild it in memory from the output below
            end
        end
        if isempty(fn), status = 'no-view'; return, end
        [out, status] = S.output(id, stageName);
        if ~strcmp(status, 'ok'), return, end
        key = [fv '#memory'];
        key = sprintf('%s#v%d', key, schema);
        if isKey(S.memo, key), V = S.memo(key); else, V = fn(out); S.memo(key) = V; end
        status = 'ok';
    end

    function Q = jobs(S)
        Q = struct();
        for f = {'queue', 'running', 'done', 'failed', 'cancelled'}
            Q.(f{1}) = S.jobList(fullfile(S.root, 'jobs', f{1}));
        end
        Q.workers = {};
        d = dir(fullfile(S.root, 'jobs', 'workers', '*.heartbeat.json'));
        for k = 1:numel(d)
            try, Q.workers{end + 1} = slJsonRead(fullfile(d(k).folder, d(k).name)); catch, end %#ok<AGROW>
        end
    end

    function k = stamp(S, id)
        d = dir(fullfile(S.root, 'runs', char(id), 'run.json'));
        if isempty(d), k = ''; else, k = sprintf('%d_%.9f', d.bytes, d.datenum); end
    end
end

methods (Access = private)
    function data = cached(S, f, reader)
        % memoise by (bytes, modified time): a changed file is re-read
        d = dir(f); stamp = sprintf('%d_%.9f', d.bytes, d.datenum);
        if isKey(S.memo, f)
            m = S.memo(f);
            if strcmp(m.stamp, stamp), data = m.data; return, end
        end
        data = reader(f);
        S.memo(f) = struct('stamp', stamp, 'data', data);
    end

    function [st, status] = stageEntry(S, id, stageName)
        st = []; status = 'not-run';
        R = S.run(id);
        k = find(strcmp({R.stages.name}, char(stageName)), 1);
        if isempty(k), status = 'unknown-stage'; return, end
        s = R.stages(k);
        if ~any(strcmp(s.status, {'done', 'cached'})), status = s.status; return, end
        if isempty(s.outputsPath), status = 'missing'; return, end
        st = s; status = 'ok';
    end

    function C = jobList(S, folder)
        C = struct('jobId', {}, 'runId', {}, 'specId', {}, 'solveline', {}, 'submitted', {}, 'state', {});
        d = dir(fullfile(folder, '*.job.json'));
        [~, state] = fileparts(folder);
        for k = 1:numel(d)
            try
                J = S.cached(fullfile(d(k).folder, d(k).name), @(p) slJsonRead(p));
                C(end + 1) = struct('jobId', txt(J, 'jobId'), 'runId', txt(J, 'runId'), 'specId', txt(J, 'specId'), ... %#ok<AGROW>
                    'solveline', txt(J, 'solveline'), 'submitted', txt(J, 'submitted'), 'state', state);
            catch
                % a job file mid-rename by the worker: listed on the next refresh
            end
        end
    end
end
end

% ================================================================================================= helpers
function r = summaryRow(R)
st = R.stages;
done = arrayfun(@(s) any(strcmp(s.status, {'done', 'cached'})), st);
sel = [st.selected];
r = struct('runId', R.runId, 'solveline', R.solveline, 'status', R.status, 'specId', R.spec.id, 'specHash', R.spec.hash, ...
    'ctxName', R.ctx.name, 'ctxHash', R.ctx.hash, 'created', R.created, 'finished', R.finished, 'wall_s', R.wall_s, ...
    'nDone', nnz(done), 'nStages', nnz(sel), 'fidelity', '', 'pointsUncapped', NaN, 'pointsCapped', NaN, ...
    'gatePass', gatesPass(st), 'dirty', isTrue(R.codeVersion, 'dirty'), 'gitRev', shortRev(R.codeVersion));
k = find(strcmp({st.name}, 'score') & done, 1);
if ~isempty(k)
    sm = st(k).summary;
    if isfield(sm, 'fidelity'), r.fidelity = char(sm.fidelity); end
    if isfield(sm, 'pointsUncapped'), r.pointsUncapped = num(sm.pointsUncapped.total); end
    if isfield(sm, 'pointsCapped'), r.pointsCapped = num(sm.pointsCapped.total); end
end
end

function r = brokenRow(id, msg)
r = struct('runId', id, 'solveline', '', 'status', ['unreadable: ' msg], 'specId', '', 'specHash', '', 'ctxName', '', ...
    'ctxHash', '', 'created', '', 'finished', '', 'wall_s', NaN, 'nDone', 0, 'nStages', 0, 'fidelity', '', ...
    'pointsUncapped', NaN, 'pointsCapped', NaN, 'gatePass', false, 'dirty', false, 'gitRev', '');
end

function T = emptyList()
names = {'runId', 'solveline', 'status', 'specId', 'specHash', 'ctxName', 'ctxHash', 'created', 'finished', 'wall_s', ...
    'nDone', 'nStages', 'fidelity', 'pointsUncapped', 'pointsCapped', 'gatePass', 'dirty', 'gitRev'};
types = {'cell', 'cell', 'cell', 'cell', 'cell', 'cell', 'cell', 'cell', 'cell', 'double', 'double', 'double', 'cell', ...
    'double', 'double', 'logical', 'logical', 'cell'};
T = table('Size', [0 numel(names)], 'VariableTypes', types, 'VariableNames', names);
end

function p = gatesPass(st)
% false as soon as one evaluated gate failed; true otherwise (a gate not evaluated is not a fail)
p = true;
for k = 1:numel(st)
    g = st(k).gate;
    if isstruct(g) && isfield(g, 'pass') && ~isempty(g.pass) && islogical(g.pass) && ~g.pass, p = false; return, end
end
end

function f = viewPath(outFile)
[d, n] = fileparts(outFile);
f = fullfile(d, [n '.view.mat']);
end

function v = num(x)
if isempty(x) || ~isnumeric(x), v = NaN; else, v = double(x(1)); end
end

function t = txt(s, f)
if isstruct(s) && isfield(s, f) && (ischar(s.(f)) || isstring(s.(f))), t = char(s.(f)); else, t = ''; end
end

function b = isTrue(s, f)
b = isstruct(s) && isfield(s, f) && ~isempty(s.(f)) && islogical(s.(f)) && s.(f);
end

function r = shortRev(cv)
r = '';
if isstruct(cv) && isfield(cv, 'gitRev') && ischar(cv.gitRev), r = cv.gitRev(1:min(8, end)); end
end
