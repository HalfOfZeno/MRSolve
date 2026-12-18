F2 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2'; MS = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass'; addpath(MS); rehash;
load(fullfile(F2,'r6_inputs.mat')); B = load(fullfile(F2,'r6_baseline_for_mass_study.mat')); opt = struct('chain', true, 'Sy', 305, 'aero', aeroO);
P = @(nm, r) fprintf('%-30s ok %d f %d tube %.3f hot %2d m1 %.3f m2 %.3f K %6.1f pts1 %.3f pts2 %.3f buck %.2f v %d%d%d %s\n', nm, r.ok, r.fail, r.tube_kg, r.hot, r.mass1, r.mass2, r.K, r.pts1, r.pts2, r.buck, r.views, r.err);
r0 = msEval(B.Mbase, I5, car5, LC5, opt); P('baseline r6Size2', r0);
T0 = B.Mbase.members; nonRule = ismember(T0.cls, {'non-primary', 'stiffness', 'strength', 'mount'}) & strcmp(T0.tube, 'N');
hT = {'A', []; 'H254', [25.4 2.413]; 'H286', [28.575 2.1082]; 'H30', [30 2.0]}; sT = {'', []; 'S159', [15.875 0.889]; 'S127', [12.7 0.889]; 'S12x1', [12 1.0]};
SET = struct('name', {}, 'M', {}, 'so', {}, 'r', {});
for i = 1:size(hT, 1), for j = 1:size(sT, 1)
    M = B.Mbase; lad = {'N','C','B','A'};
    if ~isempty(hT{i, 2}), M.tubes.H = hT{i, 2}; M.members.tube(strcmp(M.members.cls, 'hoop')) = {'H'}; lad{4} = 'H'; end
    if ~isempty(sT{j, 2}), M.tubes.S = sT{j, 2}; M.members.tube(nonRule) = {'S'}; lad = [{'S'}, lad]; end
    so = struct('ladder', {lad}, 'oneRung', true); r = msEval(M, I5, car5, LC5, opt, so); nm = strtrim([hT{i, 1} ' ' sT{j, 1}]); P(nm, r);
    SET(end + 1) = struct('name', nm, 'M', M, 'so', so, 'r', rmfield(r, 'gt')); %#ok<SAGROW>
end, end
save(fullfile(MS, 'mass_sets.mat'), 'SET', 'r0');
logf = fullfile(MS, 'greedy_log.txt');
run = {'A', 'H30', 'H30 S127'}; GR = struct();
for k = 1:numel(run)
    s = SET(strcmp({SET.name}, run{k})); EV = @(M) msEval(M, I5, car5, LC5, opt, s.so); t = tic;
    G = msGreedy(s.M, EV, run{k}, logf); GR.(matlab.lang.makeValidName(run{k})) = G;
    fprintf('--- greedy on %s (%.0f s) ---\n', run{k}, toc(t));
    for q = 1:numel(G), r = G(q).r; fprintf('%2d %-28s tube %.3f hot %2d m1 %.3f m2 %.3f K %6.1f pts1 %.3f pts2 %.3f buck %.2f\n', G(q).step, G(q).action, r.tube_kg, r.hot, r.mass1, r.mass2, r.K, r.pts1, r.pts2, r.buck); end
    fprintf('   last tried: %s\n', G(end).tried);
    save(fullfile(MS, 'mass_greedy.mat'), 'GR');
end
