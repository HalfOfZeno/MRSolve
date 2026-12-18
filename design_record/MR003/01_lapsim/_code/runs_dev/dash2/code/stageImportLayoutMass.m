function out = stageImportLayoutMass(spec, in, rc)
%STAGEIMPORTLAYOUTMASS Import stage named 'layoutMass' (20 Nov 2026, 'import' solveline of importStages): re-publishes
% the stage output of a FINISHED layout run, unchanged, under the run of another spec id, so the Mass & layout page can
% show the layout a car was built on. It runs nothing: the output is loaded from the stage cache of the named run.
%
%   def = stageImportLayoutMass()               stage definition
%   out = stageImportLayoutMass(spec, in, rc)   run it
% OPTION .layoutRun (REQUIRED): run id of the layout run in <root>/runs (its 'layoutMass' stage must have an output).
% OUTPUT out = that run's stageLayoutMass output, plus .importedFrom (.runId .specId .status .gatePass .gateMessage
%   .outputsPath). out.specId stays the layout run's own spec id: the page then names the spec the layout was made on.
% The gate of the import passes when the output was read; the layout run's own gate verdict is quoted in the message.
if nargin == 0, out = definition(); return, end
rc.progress(0, sprintf('reading the layoutMass output of run %s', in.layoutRun));
L = load(in.file, 'out');
out = L.out;
out.importedFrom = in.from;
rc.progress(1, 'done');
end

function def = definition()
def = struct();
def.name = 'layoutMass';
def.deps = {};
def.needs = {};
def.options = {'layoutRun'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
if ~isfield(sopts, 'layoutRun') || isempty(sopts.layoutRun)
    error('MRSolve:importLayoutMass:run', 'Stage layoutMass (import) needs stageOpts.layoutMass.layoutRun (the run id of the finished layout run).');
end
id = char(sopts.layoutRun);
f = fullfile(rc.root, 'runs', id, 'run.json');
if ~isfile(f), error('MRSolve:importLayoutMass:run', 'No run record %s.', f); end
R = runRecordRead(f);
k = find(strcmp({R.stages.name}, 'layoutMass'), 1);
if isempty(k) || isempty(R.stages(k).outputsPath), error('MRSolve:importLayoutMass:run', 'Run %s has no layoutMass output.', id); end
s = R.stages(k); file = fullfile(rc.root, s.outputsPath);
if ~isfile(file), error('MRSolve:importLayoutMass:file', 'The layoutMass output of run %s is no longer in the stage cache: %s', id, file); end
gp = []; gm = '';
if isstruct(s.gate), if isfield(s.gate, 'pass'), gp = s.gate.pass; end, if isfield(s.gate, 'message'), gm = char(s.gate.message); end, end
in = struct('layoutRun', id, 'file', file, 'from', struct('runId', id, 'specId', R.spec.id, 'status', s.status, 'gatePass', gp, ...
    'gateMessage', gm, 'outputsPath', strrep(s.outputsPath, '\', '/')));
key = struct('layoutRun', id, 'file', slHashFiles({file}, rc.root));
end

function g = gate(out)
f = out.importedFrom; v = 'not evaluated';
if islogical(f.gatePass) && isscalar(f.gatePass), if f.gatePass, v = 'pass'; else, v = 'FAIL'; end, end
g = struct('pass', true, 'message', sprintf('IMPORT of the layoutMass output of run %s (spec %s, stage %s); that run''s own gate: %s: %s', ...
    f.runId, f.specId, f.status, v, f.gateMessage), 'metrics', struct(), 'warnings', {{}});
if strcmp(v, 'FAIL'), g.warnings = {sprintf('the imported layout run %s failed its own gate: %s', f.runId, f.gateMessage)}; end
end

function s = summary(out)
f = out.importedFrom;
s = struct('imported', true, 'fromRun', f.runId, 'fromSpec', f.specId, 'fromStatus', f.status, 'fromGateMessage', f.gateMessage);
end
