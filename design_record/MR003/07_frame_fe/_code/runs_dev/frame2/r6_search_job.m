% frame r6 strength-gated search (18 Nov 2026, SHADOW frame2): every subset of 10 optional members on the r6 core (r6Model),
% each sized with gusset credit at 305 MPa / 1.5 recurring / 1.15 rare, CHAIN PULL ON THE CARRIER NODES (no lower engine boss assumed).
% pts = 8.8e-3 (min(K,1000) - 749) + 5.3e-3 max(K - 1000, 0) - 1.27 (tube + gussets at one per hot end). Plate stand-ins are not tube mass.
r = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(r); setup; addpath(fullfile(r,'runs','_dev','frame')); addpath(fullfile(r,'runs','_dev','frame2'),'-begin');
Q0 = load(fullfile(r,'runs','_dev','frame2','r6_inputs.mat')); I5 = Q0.I5; car5 = Q0.car5; LC5 = Q0.LC5; mounts0 = Q0.mounts0;
items = {'PMEC','PTEC','PTCU','RFR','CLDLr','CUDHr','CEEC','BXFT','F1x','cockpitFloorX'}; nI = numel(items);
rows = cell(2^nI, 9); t0 = tic;
for ib = 0:2^nI - 1
    on = logical(bitget(ib, 1:nI)); sel = items(on);
    try
        M = r6Model(I5, sel, mounts0); [Ms, o] = r6Size(I5, car5, M, LC5, struct('chain', true, 'Sy', 305));
        Rk = bfeR3Solve(Ms, I5.S, struct('clear', false)); K = Rk.K;
        pts = 8.8e-3 * (min(K, 1000) - 749) + 5.3e-3 * max(K - 1000, 0) - 1.27 * (o.tube_kg + o.gusset_kg);
        rows(ib + 1, :) = {strjoin(sel, '+'), o.fail, K, o.tube_kg, o.gusset_kg, pts, o.nGusset, o.worst, sum(struct2array(Rk.views))};
    catch err
        rows(ib + 1, :) = {strjoin(sel, '+'), NaN, NaN, NaN, NaN, -Inf, NaN, NaN, NaN};
    end
    if mod(ib, 128) == 127, T = cell2table(rows(1:ib + 1, :), 'VariableNames', {'set', 'fail', 'K', 'tube_kg', 'gusset_kg', 'pts', 'nGusset', 'worst', 'mech'}); el = toc(t0); save(fullfile(r,'runs','_dev','frame2','r6_search_partial.mat'), 'T', 'el', 'items'); end
end
T = cell2table(rows, 'VariableNames', {'set', 'fail', 'K', 'tube_kg', 'gusset_kg', 'pts', 'nGusset', 'worst', 'mech'}); T = sortrows(T, 'pts', 'descend'); el = toc(t0);
save(fullfile(r,'runs','_dev','frame2','r6_search.mat'), 'T', 'el', 'items');
