function tests = test_import_stages
%TEST_IMPORT_STAGES The 'import' solveline (importStages, 20 Nov 2026): stages that read finished results into a run
% record for the dashboard. The registry is consistent, the score import parses a text record into the shape viewScore
% reads (and invents nothing that is not in the record), the layout import re-publishes a finished run's output
% unchanged and quotes that run's own gate.
tests = functiontests(localfunctions);
end

function setup(tc)
tc.TestData.work = tempname; mkdir(tc.TestData.work);
tc.TestData.rc = struct('checkCancel', @() [], 'progress', @(~, ~) [], 'codeRoot', tc.TestData.work, 'root', tc.TestData.work);
tc.TestData.spec = struct('kind', 'struct', 'id', 'FIXA', 'hash', 'x');
end

function teardown(tc)
if isfield(tc.TestData, 'fx'), rmpath(tc.TestData.fx); clear fixLayoutRegistry fixLayoutStage, end
if isfolder(tc.TestData.work), rmdir(tc.TestData.work, 's'); end
end

function testRegistryIsConsistent(tc)
tc.verifyEqual(importStages(), {'import', 'import2'});
for sl = importStages()
    R = importStages(sl{1});
    tc.verifyEqual(numel(unique({R.name})), numel(R));
    for k = 1:numel(R)
        tc.verifyEqual(exist(R(k).fn, 'file'), 2, sprintf('stage function %s is on the path', R(k).fn));
        def = feval(R(k).fn);
        tc.verifyEqual(def.name, R(k).name);
        if ~strcmp(R(k).name, 'layoutMass'), [~, schema] = stageViews(R(k).name); tc.verifyGreaterThan(schema, 0, sprintf('stage %s has a view', R(k).name)); end
    end
end
R2 = importStages('import2'); tc.verifyEqual(R2(strcmp({R2.name}, 'score')).fn, 'stageImportScoreMat');
tc.verifyEqual(R2(strcmp({R2.name}, 'layoutMass')).fn, 'stageImportCarMass');
tc.verifyError(@() importStages('derive'), 'MRSolve:solveline');
[~, schema] = stageViews('score'); tc.verifyGreaterThan(schema, 0, 'the imported score is read through the score view');
end

function testScoreImportParsesTheTextRecord(tc)
w = tc.TestData.work; sf = fullfile(w, 'score.txt'); jf = fullfile(w, 'job.m');
put(sf, {'FIXA final: fixture headline', ...
    'MAIN SRC-A: Pmax [75 75 100 325] | capped 574.96 [75 75 100 325] | uncapped 604.69 [75.9 97.7 104.4 326.7]', ...
    'STRETCH Some winners (file.csv, transfer): stretch benchmark: Pmax [50 50 100 250] | capped 412.63 [33.8 44.1 97.4 237.3] | uncapped 412.64 [33.8 44.1 97.4 237.4]', ...
    'times s [accel skidpad autocross endurance]: [3.814 4.783 69.149 66.953] | main Tmin [3.831 5.044 NaN NaN] | stretch Tmin [3.369 4.678 NaN NaN] | bars [700 125] | 253 s'});
put(jf, {'Cc = load(fullfile(root, ''data'', ''scoring'', ''FS2027_ctx_v9z.mat''));', 'S = fsScoreCar(c2, ctx, ''qss'');'});
def = stageImportScore();
out = stageImportScore(tc.TestData.spec, def.inputs(tc.TestData.spec, struct(), struct('scoreFile', sf, 'jobFile', jf), tc.TestData.rc), tc.TestData.rc);
S = out.S;
tc.verifyEqual(S.eventNames, {'accel', 'skidpad', 'autocross', 'endurance'});
tc.verifyEqual(S.times, [3.814 4.783 69.149 66.953]); tc.verifyEqual(S.Tmin, [3.831 5.044 NaN NaN]);
tc.verifyEqual([S.pointsCapped.total, S.pointsUncapped.total], [574.96 604.69]);
tc.verifyEqual(S.pointsUncapped.perEvent, [75.9 97.7 104.4 326.7]); tc.verifyEqual(S.pointsCapped.Pmax, [75 75 100 325]);
tc.verifyEqual(S.stretch.name, 'Some winners (file.csv, transfer)'); tc.verifyEqual(S.stretch.pointsUncapped.total, 412.64);
tc.verifyEqual(S.stretch.Tmin, [3.369 4.678 NaN NaN]); tc.verifyEqual(S.bars, [700 125]); tc.verifyEqual(S.TminSource, 'SRC-A');
tc.verifyEqual(out.ctx.name, 'FS2027_ctx_v9z'); tc.verifyEqual(out.fidelity, 'qss, imported record');
tc.verifyEqual(out.timing.fsScoreCar_s, 253);
tc.verifyFalse(isfield(S, 'courses'), 'per-course results are not in the record and are not made up');
tc.verifyTrue(isnan(S.ayScale)); tc.verifyEmpty(S.barBox);
V = viewScore(out);                                    % the real score view reads it
tc.verifyEqual(V.totals.capped, 574.96); tc.verifyEqual(numel(V.events), 4); tc.verifyEmpty(V.courses.autocross);
tc.verifyEqual(V.events(3).time_s, 69.149); tc.verifyEqual(V.totals.stretchCapped, 412.63);
s = def.summary(out); tc.verifyTrue(s.imported); tc.verifyEqual(s.pointsCapped.total, 574.96);
g = def.gate(out); tc.verifyTrue(g.pass); tc.verifySubstring(g.message, 'IMPORT');
% without the job script the fidelity and the context are 'not recorded', never guessed
out2 = stageImportScore(tc.TestData.spec, def.inputs(tc.TestData.spec, struct(), struct('scoreFile', sf, 'jobFile', ''), tc.TestData.rc), tc.TestData.rc);
tc.verifyEqual(out2.ctx.name, 'not recorded'); tc.verifySubstring(out2.fidelity, 'not recorded');
put(sf, {'not a score record'});
tc.verifyError(@() stageImportScore(tc.TestData.spec, def.inputs(tc.TestData.spec, struct(), struct('scoreFile', sf, 'jobFile', ''), tc.TestData.rc), tc.TestData.rc), ...
    'MRSolve:importScore:format');
end

function testLayoutImportRepublishesAFinishedRun(tc)
w = tc.TestData.work; fx = fullfile(w, 'fx'); mkdir(fx); tc.TestData.fx = fx;
put(fullfile(fx, 'fixLayoutRegistry.m'), {'function R = fixLayoutRegistry(which)', 'if nargin < 1, R = {''fix''}; return, end', ...
    'R = cell2struct({''layoutMass'', ''Layout (fixture)'', ''3'', ''fixLayoutStage'', 6}, {''name'', ''label'', ''planNo'', ''fn'', ''step''}, 2)'';', 'end'});
put(fullfile(fx, 'fixLayoutStage.m'), {'function out = fixLayoutStage(spec, in, rc) %#ok<INUSD>', ...
    'if nargin == 0, out = struct(''name'', ''layoutMass'', ''deps'', {{}}, ''gate'', @(o) struct(''pass'', false, ''message'', ''fixture rule line fails'', ''metrics'', struct())); return, end', ...
    'out = struct(''specId'', spec.id, ''mode'', ''optimize'', ''payload'', magic(4));', 'end'});
addpath(fx);
src = runSolveline(struct('id', 'LAYOUTSPEC'), 'fix', struct('root', w, 'registry', 'fixLayoutRegistry', 'quiet', true));
tc.assertEqual(src.status, 'gateFailed', 'the fixture layout run fails its gate, as the real layout run did');
def = stageImportLayoutMass();
tc.verifyError(@() def.inputs(tc.TestData.spec, struct(), struct(), tc.TestData.rc), 'MRSolve:importLayoutMass:run');
[in, key] = def.inputs(tc.TestData.spec, struct(), struct('layoutRun', src.runId), tc.TestData.rc);
out = stageImportLayoutMass(tc.TestData.spec, in, tc.TestData.rc);
tc.verifyEqual(out.payload, magic(4)); tc.verifyEqual(out.specId, 'LAYOUTSPEC', 'the output is unchanged: it keeps the layout run''s spec id');
tc.verifyEqual(out.importedFrom.runId, src.runId); tc.verifyEqual(out.importedFrom.status, 'gateFailed');
g = def.gate(out); tc.verifyTrue(g.pass, 'the import itself passes');
tc.verifySubstring(g.message, 'FAIL: fixture rule line fails', 'and quotes the layout run''s own gate verdict');
tc.verifyNumElements(g.warnings, 1);
tc.verifyEqual(key.layoutRun, src.runId);
% the whole path: an import run whose layoutMass stage RunStore serves (done), where the source run's was gateFailed
run = runSolveline(struct('id', 'FIXA'), 'import', struct('root', w, 'registry', 'importStages', 'quiet', true, 'stages', {{'layoutMass'}}, ...
    'stageOpts', struct('layoutMass', struct('layoutRun', src.runId))));
tc.verifyEqual(run.status, 'done');
St = RunStore(w);
[~, st0] = St.output(src.runId, 'layoutMass'); tc.verifyEqual(st0, 'gateFailed');
[o1, st1] = St.output(run.runId, 'layoutMass'); tc.verifyEqual(st1, 'ok'); tc.verifyEqual(o1.payload, magic(4));
end

function put(f, lines)
fid = fopen(f, 'w'); fprintf(fid, '%s\n', lines{:}); fclose(fid);
end
