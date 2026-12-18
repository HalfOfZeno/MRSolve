% frame r6 strength-gated search 2 (18 Nov 2026, SHADOW frame2): engine as a stressed member with its LOWER rear boss (r6Model2),
% carrier plates bolted to both rear bosses (chain loop closed: chain false), wing mount loads on BT / BB and PT / PM (rev A peak levels),
% 305 MPa / 1.5 recurring / 1.15 rare, gusset credit. Every subset of 10 options. K includes the engine.
% pts = 8.8e-3 (min(K,1000) - 749) + 5.3e-3 max(K - 1000, 0) - 1.27 (tube + gussets at one per hot end).
r = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(r); setup; addpath(fullfile(r,'runs','_dev','frame')); addpath(fullfile(r,'runs','_dev','frame2'),'-begin');
Q0 = load(fullfile(r,'runs','_dev','frame2','r6_inputs.mat')); I5 = Q0.I5; car5 = Q0.car5; LC5 = Q0.LC5; mounts0 = Q0.mounts0; aeroO = Q0.aeroO;
items = {'PMEC','PTEC','PTCU','RFR','CEEC','BXFT','F1x','cockpitFloorX','noFloorXbb','noBhDiag'}; nI = numel(items);
vn = {'set', 'fail', 'K', 'tube_kg', 'gusset_kg', 'pts', 'nGusset', 'worst', 'mech', 'class_kg'}; rows = cell(2^nI, numel(vn)); t0 = tic;
for ib = 0:2^nI - 1
    on = logical(bitget(ib, 1:nI)); sel = items(on);
    try
        M = r6Model2(I5, sel, mounts0); [Ms, o, h] = r6Size2(I5, car5, M, LC5, struct('chain', false, 'Sy', 305, 'aero', aeroO));
        Rk = bfeR3Solve(Ms, I5.S, struct('clear', false)); K = Rk.K;
        pts = 8.8e-3 * (min(K, 1000) - 749) + 5.3e-3 * max(K - 1000, 0) - 1.27 * (o.tube_kg + o.gusset_kg);
        rows(ib + 1, :) = {strjoin(sel, '+'), o.fail, K, o.tube_kg, o.gusset_kg, pts, o.nGusset, o.worst, sum(struct2array(Rk.views)), h(1, 4)};
    catch err
        rows(ib + 1, :) = {strjoin(sel, '+'), NaN, NaN, NaN, NaN, -Inf, NaN, NaN, NaN, NaN};
    end
    if mod(ib, 64) == 63, T = cell2table(rows(1:ib + 1, :), 'VariableNames', vn); el = toc(t0); save(fullfile(r,'runs','_dev','frame2','r6_search2_partial.mat'), 'T', 'el', 'items'); end
end
T = cell2table(rows, 'VariableNames', vn); T = sortrows(T, 'pts', 'descend'); el = toc(t0);
save(fullfile(r,'runs','_dev','frame2','r6_search2.mat'), 'T', 'el', 'items');
