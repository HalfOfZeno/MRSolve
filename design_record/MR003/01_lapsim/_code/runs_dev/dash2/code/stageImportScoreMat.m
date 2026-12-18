function out = stageImportScoreMat(spec, in, rc)
%STAGEIMPORTSCOREMAT Import stage named 'score' (20 Nov 2026, 'import2' solveline of importStages): the WHOLE fsScoreCar
% result S of one car, read from the trace file of runs/_dev/dash2/lap/job_lap_traces.m (which re-scored the car and
% checked it against its score record), shaped like a stageScore output, so the Lap & events page shows every event,
% every course and the bars of that score. It never scores.
%   def = stageImportScoreMat()               stage definition
%   out = stageImportScoreMat(spec, in, rc)   run it
% OPTIONS .tracesFile (default <codeRoot>/runs/_dev/dash2/lap/MR003A_traces_dash.mat), .car (default 'RB')
% OUTPUT out: .specId .specHash .carHash .ctx {name hash} .fidelity .S .timing .importedFrom (.file .car .note)
if nargin == 0, out = definition(); return, end
rc.progress(0, sprintf('reading the score of car %s', in.car));
L = load(in.files.traces, 'cars', 'meta'); k = find(strcmp({L.cars.name}, in.car), 1);
if isempty(k), error('MRSolve:importScoreMat:car', 'Car %s is not in %s.', in.car, in.files.traces); end
C = L.cars(k); S = C.S; f = relName(in.files.traces, rc.codeRoot);
S.scoringMode = sprintf('%s; imported from %s (car %s)', char(fieldOr(S, 'scoringMode', '')), f, C.name);
out = struct('specId', spec.id, 'specHash', spec.hash, 'carHash', char(fieldOr(S, 'carHash', '')), ...
    'ctx', struct('name', char(L.meta.ctx), 'hash', char(L.meta.ctxHash)), 'fidelity', sprintf('%s, imported', char(S.fidelity)), 'S', S, ...
    'timing', struct('buildCar_s', NaN, 'fsScoreCar_s', NaN), 'importedFrom', struct('file', f, 'car', C.name, 'note', C.note));
rc.progress(1, 'done');
end

function def = definition()
def = struct('name', 'score', 'deps', {{}}, 'needs', {{}}, 'options', {{'tracesFile', 'car'}}, ...
    'inputs', @inputs, 'gate', @gate, 'summary', @summary);
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
f = opt(sopts, 'tracesFile', fullfile(rc.codeRoot, 'runs', '_dev', 'dash2', 'lap', 'MR003A_traces_dash.mat'));
if ~isfile(f), error('MRSolve:importScoreMat:file', 'Trace file not found: %s', f); end
in = struct('files', struct('traces', f), 'car', opt(sopts, 'car', 'RB'));
key = struct('files', slHashFiles({f}, rc.codeRoot), 'car', in.car);
end

function g = gate(out)
S = out.S;
g = struct('pass', true, 'message', sprintf('IMPORT of the fsScoreCar result of car %s (%s): %.2f capped / %.3f uncapped, stretch %.3f; times %s; bars %s', ...
    out.importedFrom.car, out.importedFrom.note, S.pointsCapped.total, S.pointsUncapped.total, S.stretch.pointsCapped.total, ...
    mat2str(round(S.times(:)', 3)), mat2str(round(S.bars))), 'metrics', struct(), 'warnings', {reshape(cellstr(fieldOr(S, 'warnings', {})), 1, [])});
end

function s = summary(out)
s = struct('fidelity', out.fidelity, 'ctx', out.ctx, 'pointsUncapped', struct('total', out.S.pointsUncapped.total), ...
    'pointsCapped', struct('total', out.S.pointsCapped.total), 'imported', true, 'fromFile', out.importedFrom.file, 'car', out.importedFrom.car);
end

function v = fieldOr(s, f, d), if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end, end
function v = opt(s, f, d), if isfield(s, f), v = char(s.(f)); else, v = d; end, end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
