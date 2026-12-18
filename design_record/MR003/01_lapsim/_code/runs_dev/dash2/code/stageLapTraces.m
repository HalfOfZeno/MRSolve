function out = stageLapTraces(spec, in, rc)
%STAGELAPTRACES Import stage 'lapTraces' (20 Nov 2026, 'import2' solveline of importStages): the suite scorer's laps
% WITH telemetry (distance, time, speed, lateral / longitudinal g, throttle, brake, rpm, gear, track x / y) of one car,
% from the trace file written by runs/_dev/dash2/lap/job_lap_traces.m, for the telemetry tab of pageLap. It never runs
% a lap: the job re-scored the car with fsScoreCar, checked the totals against the score record, and re-ran each lap
% (fsLapTraces, fsEventTimesQSS steps) only when every lap time equalled the scored one; this stage re-checks that.
%
%   def = stageLapTraces()               stage definition
%   out = stageLapTraces(spec, in, rc)   run it
% OPTIONS .tracesFile (default <codeRoot>/runs/_dev/dash2/lap/MR003A_traces_dash.mat: variables cars, meta)
%         .car        name of the car in the file (default 'RB'; the file also holds 'revA')
% OUTPUT out: .specId .specHash .car .note .file .meta .events (struct array, one per lap: event slug kind weight
%   lap_time_s s t V lat_g long_g throttle brake rpm gear x y xySource) .check (event lap_s scored_s) .checkText
if nargin == 0, out = definition(); return, end
rc.progress(0, sprintf('reading the laps of car %s', in.car));
C = pickCar(in.files.traces, in.car);
d = abs([C.check.lap_s] - [C.check.scored_s]);
out = struct('specId', spec.id, 'specHash', spec.hash, 'car', C.name, 'note', C.note, 'file', relName(in.files.traces, rc.codeRoot), ...
    'meta', C.meta, 'events', {C.events}, 'check', {C.check}, ...
    'checkText', sprintf('%d laps; largest difference to the scored lap times %.2g s', numel(d), max(d)));
rc.progress(1, 'done');
end

function def = definition()
def = struct('name', 'lapTraces', 'deps', {{}}, 'needs', {{}}, 'options', {{'tracesFile', 'car'}}, ...
    'inputs', @inputs, 'gate', @gate, 'summary', @summary);
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
f = opt(sopts, 'tracesFile', fullfile(rc.codeRoot, 'runs', '_dev', 'dash2', 'lap', 'MR003A_traces_dash.mat'));
if ~isfile(f), error('MRSolve:lapTraces:file', 'Trace file not found: %s (made by runs/_dev/dash2/lap/job_lap_traces.m).', f); end
in = struct('files', struct('traces', f), 'car', opt(sopts, 'car', 'RB'));
key = struct('files', slHashFiles({f}, rc.codeRoot), 'car', in.car);
end

function g = gate(out)
d = abs([out.check.lap_s] - [out.check.scored_s]); ok = ~isempty(d) && all(d <= 1e-9);
w = {}; if ~ok, w = {sprintf('a lap differs from its scored time by %.3g s', max(d))}; end
x = unique({out.events.xySource}); if any(startsWith(x, 'DERIVED')), w{end + 1} = 'track x / y of some laps integrated from the curvature (the track had no x / y)'; end
g = struct('pass', ok, 'message', sprintf('IMPORT of %d laps of car %s (%s): %s', numel(out.events), out.car, out.note, out.checkText), ...
    'metrics', struct('nLaps', numel(out.events)), 'warnings', {w});
end

function s = summary(out)
s = struct('car', out.car, 'nLaps', numel(out.events), 'file', out.file, 'check', out.checkText);
end

function C = pickCar(f, name)
L = load(f, 'cars', 'meta');
k = find(strcmp({L.cars.name}, name), 1);
if isempty(k), error('MRSolve:lapTraces:car', 'Car %s is not in %s (cars: %s).', name, f, strjoin({L.cars.name}, ', ')); end
C = L.cars(k); C.meta = L.meta;
end

function v = opt(s, f, d), if isfield(s, f), v = char(s.(f)); else, v = d; end, end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
