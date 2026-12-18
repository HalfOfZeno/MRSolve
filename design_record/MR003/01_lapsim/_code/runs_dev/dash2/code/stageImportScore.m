function out = stageImportScore(spec, in, rc)
%STAGEIMPORTSCORE Import stage named 'score' (20 Nov 2026, 'import' solveline of importStages): carries the TEXT RECORD
% of a finished scorer run into a run record, shaped like a stageScore output, so the Lap & events page and the run
% banner can show a car that was scored outside runSolveline. It never scores: every number is parsed from the text.
%
%   def = stageImportScore()               stage definition
%   out = stageImportScore(spec, in, rc)   run it
%
% READS (stage options; defaults are the MR003A frame r6.2 score record)
%   .scoreFile  text record with the four lines the score job writes:
%                 <headline>
%                 MAIN <Tmin source>: Pmax [..] | capped <total> [per event] | uncapped <total> [per event]
%                 STRETCH <name>: ... Pmax [..] | capped <total> [per event] | uncapped <total> [per event]
%                 times s [<event names>]: [..] | main Tmin [..] | stretch Tmin [..] | bars [..] | <n> s
%   .jobFile    the job script that wrote the record ('' = none): the fidelity (third argument of its scorer call) and
%               the scoring-context name (FS2027_ctx_...) are read from its text; without it both are 'not recorded'
% NOT in the record, so absent here (the pages show them empty): per-course times and points, the bar box and whether
% a bar is at its bound, the lateral calibration scale, the efficiency score, the scoring-context hash, the car hash.
% Per-event points are as printed in the record (one decimal); the totals are as printed (two decimals).
% OUTPUT out: .specId .specHash .carHash '' .ctx {name hash ''} .fidelity .S .timing .importedFrom (.file .job .lines)
if nargin == 0, out = definition(); return, end
rc.progress(0, 'reading the score record');
tx = cellstr(readlines(in.files.score, 'Encoding', 'UTF-8')); tx = tx(~cellfun(@(s) isempty(strtrim(s)), tx));
iM = find(startsWith(tx, 'MAIN '), 1); iS = find(startsWith(tx, 'STRETCH '), 1); iT = find(startsWith(tx, 'times s'), 1);
if isempty(iM) || isempty(iS) || isempty(iT)
    error('MRSolve:importScore:format', 'Score record %s does not have the MAIN / STRETCH / times lines.', in.files.score);
end
[mSrc, mP] = pointsLine(tx{iM}, 'MAIN'); [sName, sP] = pointsLine(tx{iS}, 'STRETCH');
tk = regexp(tx{iT}, '^times s \[([^\]]*)\]:\s*(\[[^\]]*\])\s*\|\s*main Tmin\s*(\[[^\]]*\])\s*\|\s*stretch Tmin\s*(\[[^\]]*\])\s*\|\s*bars\s*(\[[^\]]*\])\s*\|\s*([\d.]+)\s*s', 'tokens', 'once');
if isempty(tk), error('MRSolve:importScore:format', 'Score record %s: the times line was not understood.', in.files.score); end
names = strsplit(strtrim(tk{1})); times = vec(tk{2}); Tmin = vec(tk{3}); sTmin = vec(tk{4}); bars = vec(tk{5}); wall = str2double(tk{6});
n = numel(names);
if any([numel(times), numel(Tmin), numel(sTmin), numel(mP.capped), numel(mP.uncapped), numel(mP.Pmax), numel(sP.capped), numel(sP.uncapped)] ~= n)
    error('MRSolve:importScore:format', 'Score record %s: the per-event vectors do not all have %d entries.', in.files.score, n);
end
fid = 'not recorded'; ctxName = 'not recorded'; job = '';
if ~isempty(in.files.job)
    js = fileread(in.files.job); job = relName(in.files.job, rc.codeRoot);
    t = regexp(js, 'fsScoreCar\([^,()]+,[^,()]+,\s*''(\w+)''\)', 'tokens', 'once'); if ~isempty(t), fid = t{1}; end
    t = regexp(js, '(FS2027_ctx_\w+)', 'tokens', 'once'); if ~isempty(t), ctxName = t{1}; end
end
src = relName(in.files.score, rc.codeRoot);
S = struct();
S.fidelity = fid; S.TminSource = mSrc; S.scoringMode = sprintf('imported text record %s', src); S.carHash = '';
S.eventNames = names; S.times = times; S.Tmin = Tmin;
S.pointsUncapped = struct('total', mP.uncappedTotal, 'perEvent', mP.uncapped, 'efficiency', NaN);
S.pointsCapped = struct('total', mP.cappedTotal, 'perEvent', mP.capped, 'Pmax', mP.Pmax, 'efficiency', NaN, ...
    'efficiencyNote', 'not in the imported record', 'totalWithEfficiency', NaN);
S.stretch = struct('name', sName, 'Tmin', sTmin, 'Pmax', sP.Pmax, ...
    'pointsUncapped', struct('total', sP.uncappedTotal, 'perEvent', sP.uncapped), ...
    'pointsCapped', struct('total', sP.cappedTotal, 'perEvent', sP.capped));
S.bars = bars; S.barBox = []; S.barsBoundActive = []; S.ayScale = NaN;
S.warnings = {sprintf('IMPORTED text record (%s): per-course results, bar box, calibration scale and efficiency are not in it', src)};
out = struct('specId', spec.id, 'specHash', spec.hash, 'carHash', '', 'ctx', struct('name', ctxName, 'hash', ''), ...
    'fidelity', sprintf('%s, imported record', fid), 'S', S, 'timing', struct('buildCar_s', NaN, 'fsScoreCar_s', wall), ...
    'importedFrom', struct('file', src, 'job', job, 'lines', {reshape(tx, 1, [])}));
rc.progress(1, 'done');
end

function def = definition()
def = struct();
def.name = 'score';
def.deps = {};
def.needs = {};
def.options = {'scoreFile', 'jobFile'};
def.inputs = @inputs;
def.gate = @gate;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
d = fullfile(rc.codeRoot, 'runs', '_dev');
f = struct('score', opt(sopts, 'scoreFile', fullfile(d, 'cadpack', 'score_MR003A_r6p2_both.txt')), ...
    'job', opt(sopts, 'jobFile', fullfile(d, 'mrq', 'done', 'c050.m')));
need = struct2cell(f)'; need = need(~cellfun(@isempty, need));
for k = 1:numel(need)
    if ~isfile(need{k}), error('MRSolve:importScore:file', 'Input file not found: %s', need{k}); end
end
in = struct('files', f);
key = struct('files', slHashFiles(need, rc.codeRoot));
end

function g = gate(out)
S = out.S;
g = struct('pass', true, 'message', sprintf('IMPORT of the score record %s: %.2f capped / %.2f uncapped (%s; Tmin %s); headline: %s', ...
    out.importedFrom.file, S.pointsCapped.total, S.pointsUncapped.total, out.fidelity, S.TminSource, out.importedFrom.lines{1}), ...
    'metrics', struct(), 'warnings', {S.warnings});
end

function s = summary(out)
% the fields the run banner and RunStore.list read from a 'score' stage (stageScore's summary), plus the import mark
s = struct('fidelity', out.fidelity, 'ctx', out.ctx, 'pointsUncapped', struct('total', out.S.pointsUncapped.total), ...
    'pointsCapped', struct('total', out.S.pointsCapped.total), 'imported', true, 'fromFile', out.importedFrom.file);
end

% ------------------------------------------------------------------------------------------------- helpers
function [name, P] = pointsLine(s, tag)
tk = regexp(s, ['^' tag '\s+(.*?):\s*(?:[^|]*?)Pmax\s*(\[[^\]]*\])\s*\|\s*capped\s*([\d.]+)\s*(\[[^\]]*\])\s*\|\s*uncapped\s*([\d.]+)\s*(\[[^\]]*\])'], 'tokens', 'once');
if isempty(tk), error('MRSolve:importScore:format', 'Score record: the %s line was not understood: %s', tag, s); end
name = strtrim(tk{1});
P = struct('Pmax', vec(tk{2}), 'cappedTotal', str2double(tk{3}), 'capped', vec(tk{4}), 'uncappedTotal', str2double(tk{5}), 'uncapped', vec(tk{6}));
end

function v = vec(s)
v = sscanf(strrep(strrep(s, '[', ''), ']', ''), '%f')';
end

function v = opt(s, f, d), if isfield(s, f), v = char(s.(f)); else, v = d; end, end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
