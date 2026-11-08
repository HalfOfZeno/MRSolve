function runRecordValidate(rec)
%RUNRECORDVALIDATE Check that rec is a well-formed 'MRSolve.run/1' run record; ERROR (MRSolve:run:schema) otherwise.
%
%   runRecordValidate(rec)
%
% Checks presence and basic type of every top-level field, the run id form, the status vocabularies, and that every
% stage entry has the runRecordStage fields. It does not check values against the code (that is the tests' job).
need = {'schema', 'runId', 'solveline', 'status', 'created', 'started', 'finished', 'wall_s', 'attempt', 'attempts', ...
    'spec', 'ctx', 'codeVersion', 'machine', 'job', 'opts', 'stages', 'warnings', 'error'};
if ~isstruct(rec) || ~isscalar(rec)
    bad('the record must be a scalar struct');
end
miss = setdiff(need, fieldnames(rec));
if ~isempty(miss), bad(sprintf('missing field(s) %s', strjoin(miss, ', '))); end
if ~strcmp(rec.schema, 'MRSolve.run/1'), bad(sprintf('schema ''%s'' (expected MRSolve.run/1)', char(rec.schema))); end
if ~ischar(rec.runId) || isempty(regexp(rec.runId, '^\d{8}T\d{6}_[0-9a-f]{6}$', 'once'))
    bad(sprintf('runId ''%s'' is not of the form yyyyMMddTHHmmss_xxxxxx', char(rec.runId)));
end
runStates = {'running', 'done', 'failed', 'gateFailed', 'cancelled', 'interrupted'};
if ~any(strcmp(rec.status, runStates)), bad(sprintf('run status ''%s'' (allowed: %s)', char(rec.status), strjoin(runStates, ' '))); end
for f = {'kind', 'id', 'hash', 'file', 'header'}
    if ~isfield(rec.spec, f{1}), bad(['spec.' f{1} ' missing']); end
end
for f = {'id', 'parent', 'reason', 'status'}
    if ~isfield(rec.spec.header, f{1}), bad(['spec.header.' f{1} ' missing']); end
end
for f = {'gitRev', 'dirty', 'dirtyFiles', 'gitError', 'codeRoot'}
    if ~isfield(rec.codeVersion, f{1}), bad(['codeVersion.' f{1} ' missing']); end
end
for f = {'host', 'computer', 'matlab', 'release', 'numCores', 'pid', 'pool'}
    if ~isfield(rec.machine, f{1}), bad(['machine.' f{1} ' missing']); end
end
if ~isstruct(rec.stages) || isempty(rec.stages), bad('stages must be a non-empty struct array'); end
stFields = fieldnames(runRecordStage(struct('name', 'x', 'label', '', 'planNo', '', 'fn', '', 'step', 0)));
miss = setdiff(stFields, fieldnames(rec.stages));
if ~isempty(miss), bad(sprintf('stage field(s) %s missing', strjoin(miss, ', '))); end
stStates = {'pending', 'running', 'done', 'cached', 'failed', 'gateFailed', 'cancelled', 'skipped', 'notRun', 'interrupted'};
for k = 1:numel(rec.stages)
    if ~any(strcmp(rec.stages(k).status, stStates))
        bad(sprintf('stage %s status ''%s'' (allowed: %s)', rec.stages(k).name, char(rec.stages(k).status), strjoin(stStates, ' ')));
    end
end
end

function bad(msg)
error('MRSolve:run:schema', 'Malformed run record: %s.', msg);
end
