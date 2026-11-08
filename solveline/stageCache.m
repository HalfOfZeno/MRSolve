function varargout = stageCache(action, varargin)
%STAGECACHE Content-addressed cache (and checkpoint store) of MRSolve stage outputs.
%
%   [h, manifest] = stageCache('codeHash', stageFn, deps, codeRoot)
%   key           = stageCache('key', stageName, codeHash, inputsHash)
%   [hit, out, meta, file] = stageCache('get', cacheRoot, stageName, key)
%   file          = stageCache('put', cacheRoot, stageName, key, out, meta)
%   file          = stageCache('path', cacheRoot, stageName, key)
%   stageCache('clear', cacheRoot)            delete every cached stage output
%   stageCache('clear', cacheRoot, stageName) delete one stage's outputs
%
% KEY = contentHash(stage name, stage CODE hash, stage INPUTS hash). Nothing else enters: no date, no run id, no
% hand-set version number. A stage is re-run exactly when its code or its inputs change.
%
% CODE HASH ('codeHash'): slHashFiles over
%   - the stage function's own file (which(stageFn)) - its gate, summary and input rules live there too, and
%   - every declared dependency in deps (cellstr), each one of
%       'fn:<name>'      the file which(<name>) resolves to (e.g. 'fn:fsScoreCar', 'fn:buildCar')
%       '<folder>'       every file under it, recursively (relative to codeRoot unless absolute), EXCEPT folders named
%                        cache / .git / archive / results and editor temp files (*.asv, *.autosave, *~, *.tmp):
%                        car/cache is the kinematics memo carDerive writes while a stage runs
%       '<file>'         that file (relative to codeRoot unless absolute)
%   An unresolvable dependency is an ERROR (MRSolve:cache:dep): a registry that names a missing file is a bug, and
%   silently skipping it would let stale outputs through. Declared dependencies may over-approximate the call tree
%   (whole library folders): that only costs extra re-runs, never a wrong cache hit.
%
% STORE: <cacheRoot>/<stageName>/<key>.mat (variables out, meta) + <key>.json (meta, human-readable). cacheRoot is
% <root>/runs/_cache for runSolveline. Writes are atomic (temp file + rename), so a run killed mid-write leaves no
% half file; the outputs of every finished stage survive a crash, and the re-run (same inputs) resumes from them.
% A file that exists but cannot be loaded is moved to <key>.corrupt.mat and reported as a miss (warning
% MRSolve:cache:corrupt), so a damaged entry can be inspected and never blocks a re-run.
%
% meta (struct, JSON-able): stage, key, codeHash, inputsHash, runId, created (ISO UTC), wall_s, matlab.
switch action
    case 'codeHash'
        [varargout{1}, varargout{2}] = codeHash(varargin{:});
    case 'key'
        narginchk(4, 4);
        [stageName, ch, ih] = varargin{:};
        varargout{1} = contentHash(struct('stage', char(stageName), 'codeHash', char(ch), 'inputsHash', char(ih)));
    case 'path'
        varargout{1} = entryPath(varargin{:});
    case 'get'
        [varargout{1:4}] = getEntry(varargin{:});
    case 'put'
        varargout{1} = putEntry(varargin{:});
    case 'clear'
        clearEntries(varargin{:});
    otherwise
        error('MRSolve:cache:action', 'stageCache: unknown action ''%s'' (codeHash | key | get | put | path | clear).', action);
end
end

% ------------------------------------------------------------------------------------------------- code hash
function [h, manifest] = codeHash(stageFn, deps, codeRoot)
if nargin < 3, error('MRSolve:cache:args', 'stageCache(''codeHash'', stageFn, deps, codeRoot)'); end
if ischar(deps), deps = {deps}; end
if ~iscellstr(deps), error('MRSolve:cache:dep', 'Stage %s: deps must be a cellstr.', stageFn); end
f = which(stageFn);
if isempty(f) || ~isfile(f)
    error('MRSolve:cache:noStageFile', 'Stage function %s is not on the MATLAB path (run setup).', stageFn);
end
files = {f};
for k = 1:numel(deps)
    d = deps{k};
    if startsWith(d, 'fn:')
        w = which(d(4:end));
        if isempty(w) || ~isfile(w)
            error('MRSolve:cache:dep', 'Stage %s declares dependency %s, which is not on the MATLAB path (got ''%s'').', stageFn, d, w);
        end
        files{end + 1} = w; %#ok<AGROW>
        continue
    end
    p = d;
    if ~isAbsolute(p), p = fullfile(codeRoot, p); end
    if isfolder(p)
        files = [files, folderFiles(p)]; %#ok<AGROW>
    elseif isfile(p)
        files{end + 1} = p; %#ok<AGROW>
    else
        error('MRSolve:cache:dep', 'Stage %s declares dependency %s: no such file or folder (%s).', stageFn, d, p);
    end
end
[h, manifest] = slHashFiles(files, codeRoot);
end

function files = folderFiles(p)
d = dir(fullfile(p, '**', '*'));
d = d(~[d.isdir]);
files = fullfile({d.folder}, {d.name});
skipDir = {'cache', '.git', 'archive', 'results'};
keep = true(size(files));
for k = 1:numel(files)
    seg = strsplit(strrep(files{k}(numel(p) + 1:end), '\', '/'), '/');
    nm = seg{end};
    keep(k) = ~any(ismember(seg(1:end - 1), skipDir)) && ~endsWith(nm, {'.asv', '.autosave', '~', '.tmp'});
end
files = files(keep);
end

function tf = isAbsolute(p)
tf = startsWith(p, '/') || startsWith(p, '\\') || ~isempty(regexp(p, '^[A-Za-z]:[\\/]', 'once'));
end

% ------------------------------------------------------------------------------------------------- store
function file = entryPath(cacheRoot, stageName, key)
if isempty(regexp(key, '^[0-9a-f]{16}$', 'once'))
    error('MRSolve:cache:key', 'stageCache: key must be 16 lower-case hex characters (got ''%s'').', key);
end
file = fullfile(cacheRoot, stageName, [key '.mat']);
end

function [hit, out, meta, file] = getEntry(cacheRoot, stageName, key)
file = entryPath(cacheRoot, stageName, key);
hit = false; out = []; meta = struct();
if ~isfile(file), return, end
try
    L = load(file, 'out', 'meta');
    if ~isfield(L, 'out') || ~isfield(L, 'meta')
        error('MRSolve:cache:incomplete', 'variables out / meta missing');
    end
catch ME
    bad = strrep(file, '.mat', '.corrupt.mat');
    slMove(file, bad, true);
    warning('MRSolve:cache:corrupt', 'Stage cache entry %s could not be loaded (%s); moved to %s and treated as a miss.', file, ME.message, bad);
    return
end
hit = true; out = L.out; meta = L.meta;
end

function file = putEntry(cacheRoot, stageName, key, out, meta) %#ok<INUSL> (out, meta are saved by name)
file = entryPath(cacheRoot, stageName, key);
folder = fileparts(file);
if ~isfolder(folder), mkdir(folder); end
tmp = fullfile(folder, sprintf('%s.%s.tmp.mat', key, slRandHex(8)));
save(tmp, 'out', 'meta', '-v7');
w = whos('-file', tmp);
if ~all(ismember({'out', 'meta'}, {w.name}))
    % -v7 skips variables over 2 GB with only a warning: never leave such an entry behind
    save(tmp, 'out', 'meta', '-v7.3');
    w = whos('-file', tmp);
    if ~all(ismember({'out', 'meta'}, {w.name}))
        delete(tmp);
        error('MRSolve:cache:save', 'Stage %s: could not save its output to %s.', stageName, tmp);
    end
end
[ok, why] = slMove(tmp, file, true);
if ~ok
    error('MRSolve:cache:save', 'Stage %s: could not move %s to %s (%s).', stageName, tmp, file, why);
end
slJsonWrite(strrep(file, '.mat', '.json'), meta);
end

function clearEntries(cacheRoot, stageName)
if nargin < 2
    target = cacheRoot;
else
    target = fullfile(cacheRoot, stageName);
end
if isfolder(target), rmdir(target, 's'); end
end
