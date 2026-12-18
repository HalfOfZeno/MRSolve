% mhbLapTraces.m (20 Nov 2026, SHADOW runs/_dev/mhb; queue job e022) - lap traces of MR003A with aero rev B "RB" (dash2 PAUSE_NOTES next step, public route only)
% 1. load runs\_dev\dash2\lap\MR003A_r6p2_score.mat (S, c2, ctx); 2. RB maps with a2Map on c2's rev A maps (PP.RB from job e020); re-score, check 605.761 uncapped;
% 3. L = fsLapTraces(cR, ctx, SR); accel / skidpad by tracks_fsae + lap_sim, accepted only if their times equal SR.timesRaw; 4. save .mat + one CSV per event.
LT = struct(); LT.R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(LT.R0); setup; addpath(fullfile(LT.R0, 'runs', '_dev', 'aero2'), '-begin');
LT.D = fullfile(LT.R0, 'runs', '_dev', 'dash2', 'lap'); LT.O = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_lap'; if ~isfolder(LT.O), mkdir(LT.O); end
Z = load(fullfile(LT.D, 'MR003A_r6p2_score.mat')); c2 = Z.c2; ctx = Z.ctx; S0 = Z.S; fprintf('score file vars: %s\n', strjoin(fieldnames(Z)', ' '));
tx = splitlines(string(fileread(fullfile(LT.R0, 'runs', '_dev', 'mhb', 'mrq', 'done', 'e020.m')))); for j = find(startsWith(tx, 'm0f = ') | startsWith(tx, 'PP.RB.'))', eval(strrep(tx(j), 'cA.aero', 'c2.aero')); end
cR = c2; cR.aero.maps.full = a2Map(c2.aero.maps.full, PP.RB, 'full', 90, 'RB'); cR.aero.maps.wings = a2Map(c2.aero.maps.wings, PP.RB, 'wings', 90, 'RB'); LT.aero = 'rev B RB';
SR = fsScoreCar(cR, ctx, 'qss'); fprintf('S fields: %s\n', strjoin(fieldnames(SR)', ' '));
try, fprintf('RB score: %s\n', jsonencode(struct('capped', SR.total, 'raw', SR.timesRaw))); catch, end
L = fsLapTraces(cR, ctx, SR); fprintf('L fields: %s\n', strjoin(fieldnames(L)', ' '));
ev = struct(); fn = fieldnames(L);
for k = 1:numel(fn), v = L.(fn{k}); if isstruct(v) && isscalar(v), ev.(fn{k}) = v; end, end
try
    ft = tracks_fsae(cR.sim.mesh_m, L.veh); fprintf('tracks_fsae fields: %s\n', strjoin(fieldnames(ft)', ' '));
    for nm = {'accel', 'skidpad'}, r = lap_sim(ft.(nm{1}), L.veh, L.ggv, cR.sim.n_loops); ev.(nm{1}) = r; tt = NaN; for f = {'lapTime', 'time', 't_lap', 'T'}, if isfield(r, f{1}) && isscalar(r.(f{1})), tt = r.(f{1}); end, end
        fprintf('%s lap_sim fields: %s | time %.3f (score raw %s)\n', nm{1}, strjoin(fieldnames(r)', ' '), tt, jsonencode(SR.timesRaw)); end
catch err, fprintf('accel / skidpad step: %s\n', err.message); end
% CSV per event: every numeric vector field of the majority length
en = fieldnames(ev); LT.files = {};
for k = 1:numel(en)
    r = ev.(en{k}); f = fieldnames(r); n = cellfun(@(x) numel(r.(x)) * (isnumeric(r.(x)) && isvector(r.(x))), f); if ~any(n > 10), continue, end
    N = mode(n(n > 10)); keep = f(n == N); T = table(); for j = 1:numel(keep), T.(keep{j}) = r.(keep{j})(:); end
    fcsv = fullfile(LT.D, sprintf('MR003A_RB_%s_trace.csv', en{k})); writetable(T, fcsv); copyfile(fcsv, LT.O); LT.files{end + 1} = fcsv; fprintf('%s: %d rows, columns %s\n', en{k}, N, strjoin(keep', ' '));
end
LT.SR = SR; LT.S0 = S0; save(fullfile(LT.D, 'MR003A_traces.mat'), 'L', 'ev', 'LT', 'cR', '-v7.3'); fprintf('saved MR003A_traces.mat and %d CSVs\n', numel(LT.files));
