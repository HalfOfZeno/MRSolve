F2 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2';
MS = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass';
addpath(MS);
load(fullfile(F2,'r6_inputs.mat'));
B = load(fullfile(F2,'r6_baseline_for_mass_study.mat'));
opt = struct('chain', true, 'Sy', 305, 'aero', aeroO);
tic; [Ms, o, h] = r6Size2(I5, car5, B.Mbase, LC5, opt); tSize = toc;
tic; R = bfeR3Solve(Ms, I5.S, struct('clear', false)); tSolve = toc;
fprintf('BASE fail %d tube_kg %.4f gusset_kg %.3f nGusset %d hotEnds %d worst %.4f passes %d\n', o.fail, o.tube_kg, o.gusset_kg, o.nGusset, sum(o.Q.gtable.hotEnds(strcmp(o.Q.gtable.status,'gusset'))), o.worst, o.passes);
fprintf('K %.2f zeroModes %d\n', R.K, R.zeroModes); disp(R.views);
fprintf('tSize %.1f s, tSolve %.1f s\n', tSize, tSolve);
disp(h);
disp(fieldnames(R)');
disp(fieldnames(Ms)');
disp(Ms.tubes);
disp(B.sel); disp(B.legs);
T = Ms.members; T.note = cellfun(@(s) s(1:min(end,60)), T.note, 'uni', 0);
disp(T);
which bfeBuild -all
which bfeR3Solve -all
which frameLoadCasesFE -all
which frameFE -all
whos
