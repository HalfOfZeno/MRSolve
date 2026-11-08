function rec = runRecordRead(where, root)
%RUNRECORDREAD Read and normalise a run record (runs/<runId>/run.json).
%
%   rec = runRecordRead(runJsonFile)
%   rec = runRecordRead(runDir)
%   rec = runRecordRead(runId, root)        root = the run root (default slRoot()): reads <root>/runs/<runId>/run.json
%
% Normalises jsondecode's conventions back to the writer's types, so code can rely on them:
%   .stages     1 x N struct array (never a cell)
%   .warnings, .attempts, .stages(k).warnings, .codeVersion.dirtyFiles   row cell arrays ({} when empty)
%   null numbers (NaN / Inf when written, e.g. wall_s of a stage that never ran) -> NaN
% Then validates the schema (runRecordValidate). A missing record is an ERROR (MRSolve:run:missing).
if nargin < 2 || isempty(root), root = slRoot(); end
where = char(where);
if isfile(where)
    file = where;
elseif isfolder(where)
    file = fullfile(where, 'run.json');
else
    file = fullfile(root, 'runs', where, 'run.json');
end
if ~isfile(file)
    error('MRSolve:run:missing', 'No run record %s.', file);
end
rec = slJsonRead(file);
rec.warnings = rowCell(rec.warnings);
rec.attempts = rowCell(rec.attempts);
rec.wall_s = num(rec.wall_s);
if isfield(rec, 'codeVersion') && isfield(rec.codeVersion, 'dirtyFiles')
    rec.codeVersion.dirtyFiles = rowCell(rec.codeVersion.dirtyFiles);
end
s = rec.stages;
if iscell(s)
    s = [s{:}];     % identical field lists by construction (runRecordStage); a mismatch errors here, loudly
end
s = reshape(s, 1, []);
for k = 1:numel(s)
    s(k).warnings = rowCell(s(k).warnings);
    s(k).wall_s = num(s(k).wall_s);
end
rec.stages = s;
runRecordValidate(rec);
end

function c = rowCell(x)
if isempty(x)
    c = {};
elseif ischar(x)
    c = {x};
elseif iscell(x)
    c = reshape(x, 1, []);
elseif isstruct(x)
    c = num2cell(reshape(x, 1, []));
else
    c = {x};
end
end

function v = num(x)
if isempty(x), v = NaN; else, v = x; end
end
