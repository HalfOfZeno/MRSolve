function tests = test_page_lap_telemetry
%TEST_PAGE_LAP_TELEMETRY Lap & events page telemetry tab (20 Nov 2026), headless: the trace import stages (stageLapTraces,
% stageImportScoreMat) on a small trace file written into a temporary folder (invented numbers), the view and the tab.
% Run B's trace beside run A; a run without the stage shows a note in the tab, never an error; the points tabs still draw.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
w = tempname; mkdir(w); tc.TestData.work = w;
tc.TestData.rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', w, 'root', w);
tc.TestData.spec = struct('kind', 'struct', 'id', 'FIXA', 'hash', 'x');
% a score S through the text-record import (the same fixture as test_import_stages)
sf = fullfile(w, 'score.txt'); fid = fopen(sf, 'w');
fprintf(fid, '%s\n', 'FIXA final: fixture', 'MAIN SRC-A: Pmax [75 75 100 325] | capped 574.96 [75 75 100 325] | uncapped 604.69 [75.9 97.7 104.4 326.7]', ...
    'STRETCH S (f.csv): x: Pmax [50 50 100 250] | capped 412.63 [33.8 44.1 97.4 237.3] | uncapped 412.64 [33.8 44.1 97.4 237.4]', ...
    'times s [accel skidpad autocross endurance]: [3.814 4.783 69.149 66.953] | main Tmin [3.831 5.044 NaN NaN] | stretch Tmin [3.369 4.678 NaN NaN] | bars [700 125] | 253 s');
fclose(fid);
d = stageImportScore(); o = stageImportScore(tc.TestData.spec, d.inputs(tc.TestData.spec, struct(), struct('scoreFile', sf, 'jobFile', ''), tc.TestData.rc), tc.TestData.rc);
S = o.S; S.fidelity = 'qss';
cars = struct('name', {'revA', 'RB'}, 'note', {'fixture car A', 'fixture car B'}, 'S', {S, S}, 'events', {lapSet(1), lapSet(1.02)}, 'check', {checks(0), checks(0)});
meta = struct('made', 'now', 'job', 'fixture', 'ctx', 'FIX_ctx', 'ctxHash', 'abc', 'TminSource', 'SRC-A', 'frame', 'x', 'corners', 'y'); %#ok<NASGU>
tc.TestData.file = fullfile(w, 'traces.mat'); save(tc.TestData.file, 'cars', 'meta');
bad = cars; bad(2).check = checks(0.01); cars = bad; save(fullfile(w, 'bad.mat'), 'cars', 'meta');
end

function teardownOnce(tc)
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testStagesReadTheTraceFile(tc)
rc = tc.TestData.rc; sp = tc.TestData.spec; d = stageLapTraces();
out = stageLapTraces(sp, d.inputs(sp, struct(), struct('tracesFile', tc.TestData.file, 'car', 'RB'), rc), rc);
tc.verifyEqual(out.car, 'RB'); tc.verifyNumElements(out.events, 3); tc.verifyTrue(d.gate(out).pass);
tc.verifyError(@() stageLapTraces(sp, d.inputs(sp, struct(), struct('tracesFile', tc.TestData.file, 'car', 'XX'), rc), rc), 'MRSolve:lapTraces:car');
ob = stageLapTraces(sp, d.inputs(sp, struct(), struct('tracesFile', fullfile(tc.TestData.work, 'bad.mat'), 'car', 'RB'), rc), rc);
tc.verifyFalse(d.gate(ob).pass, 'a lap that differs from its scored time fails the gate');
ds = stageImportScoreMat();
os = stageImportScoreMat(sp, ds.inputs(sp, struct(), struct('tracesFile', tc.TestData.file, 'car', 'revA'), rc), rc);
tc.verifyEqual(os.S.pointsCapped.total, 574.96); tc.verifyEqual(os.ctx.name, 'FIX_ctx'); tc.verifySubstring(os.fidelity, 'imported');
V = viewScore(os); tc.verifyEqual(V.totals.uncapped, 604.69);
s = ds.summary(os); tc.verifyEqual(s.pointsCapped.total, 574.96); tc.verifyTrue(s.imported);
end

function testViewIsSmallAndComplete(tc)
V = viewLapTraces(outOf(tc, 'revA'));
[fn, schema] = stageViews('lapTraces'); tc.verifyEqual(func2str(fn), 'viewLapTraces'); tc.verifyEqual(V.schema, schema);
tc.verifyLessThan(numel(getByteStreamFromArray(V)), 5e6);
tc.verifyEqual({V.laps.label}, {'accel', 'autocross C1', 'endurance E1'});
tc.verifyLessThanOrEqual(numel(V.laps(3).s), 4001, 'a long lap is thinned to at most 4000 points (plus its end)');
tc.verifyEqual(V.laps(3).s(end), 5000, 'the last point is kept');
q = V.laps(1).summary; tc.verifyEqual(q{strcmp(q(:, 1), 'lap time (s)'), 2}, '3.814');
tc.verifyEqual(q{strcmp(q(:, 1), 'top speed (km/h)'), 2}, sprintf('%.1f', 3.6 * 30));
end

function testTabDraws(tc)
VA = viewLapTraces(outOf(tc, 'RB')); VB = viewLapTraces(outOf(tc, 'revA'));
store = struct('view', @(id, st) pick(id, st, VA, VB));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageLap(f); P.render(store, 'A', 'B');
tc.verifySubstring(P.ui.note.Text, 'Stage score: unknown-stage', 'no score stage: the points tabs say so');
tc.verifySubstring(P.ui.telNote.Text, 'car RB'); tc.verifyEqual(P.ui.lap.Value, 2, 'the tab opens on the first autocross lap');
for a = [P.ui.axMap, P.ui.axSpeed, P.ui.axGear, P.ui.axGG], tc.verifyNotEmpty(a.Children); end
tc.verifyNumElements(findobj(P.ui.axSpeed.Children, 'Type', 'line'), 2, 'run B''s speed trace of the same lap is drawn beside A''s');
tc.verifyGreaterThan(height(P.ui.lapTable.Data), 10);
for k = P.ui.lap.ItemsData
    P.ui.lap.Value = k; P.ui.lap.ValueChangedFcn([], []);
    tc.verifyNotEmpty(P.ui.axMap.Children, sprintf('lap %d draws', k));
end
end

function testRunWithoutTheStageShowsANote(tc)
store = struct('view', @(~, ~) deal([], 'unknown-stage'));
f = uifigure('Visible', 'off'); c = onCleanup(@() delete(f));
P = pageLap(f); P.render(store, 'A', '');
tc.verifySubstring(P.ui.telNote.Text, 'Stage lapTraces: unknown-stage');
tc.verifyEmpty(P.ui.axSpeed.Children); tc.verifyEqual(height(P.ui.lapTable.Data), 0);
end

% ------------------------------------------------------------------------------------------------- helpers
function out = outOf(tc, car)
rc = tc.TestData.rc; sp = tc.TestData.spec; d = stageLapTraces();
out = stageLapTraces(sp, d.inputs(sp, struct(), struct('tracesFile', tc.TestData.file, 'car', car), rc), rc);
end

function [V, st] = pick(id, stage, VA, VB)
st = 'ok';
if ~strcmp(stage, 'lapTraces'), V = []; st = 'unknown-stage'; return, end
if strcmp(id, 'B'), V = VB; else, V = VA; end
end

function E = lapSet(f)
E = [lap('accel', '', 'rule', 1, 75, 3.814, f, false), lap('autocross', 'C1', 'real', 0.6, 900, 69.149, f, true), lap('endurance', 'E1', 'generated', 1, 5000, 66.953, f, false)];
end

function e = lap(ev, slug, kind, w, L, T, f, xy)
s = linspace(0, L, max(2, round(L / 0.5)) + 1)'; V = f * (20 + 10 * sin(2 * pi * s / max(L, 1))); t = cumtrapz(s, 1 ./ V); n = numel(s);
x = cos(2 * pi * s / L) * L / (2 * pi); y = sin(2 * pi * s / L) * L / (2 * pi); src = 'track x / y';
if ~xy, src = 'DERIVED: integrated from the track curvature'; end
e = struct('event', ev, 'slug', slug, 'kind', kind, 'weight', w, 'lap_time_s', T, 's', s, 't', t, 'V', V, 'lat_g', 1.5 * sin(4 * pi * s / L), ...
    'long_g', 0.9 * cos(4 * pi * s / L), 'throttle', max(0, cos(4 * pi * s / L)), 'brake', max(0, -cos(4 * pi * s / L)), 'rpm', 8000 + 4000 * sin(2 * pi * s / L), ...
    'gear', 1 + mod(floor(s / max(L / 5, 1)), 5), 'x', x, 'y', y, 'xySource', src);
e.lat_g = e.lat_g(1:n); 
end

function c = checks(dd)
c = struct('event', {'accel', 'autocross C1', 'endurance E1'}, 'lap_s', {3.814, 69.149, 66.953 + dd}, 'scored_s', {3.814, 69.149, 66.953});
end
