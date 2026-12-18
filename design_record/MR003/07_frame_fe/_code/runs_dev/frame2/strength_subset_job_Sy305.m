% Sy 305 variant (17 Nov 2026 20:20): FS T 3.2.4 NON-welded yield 305 MPa on every section, to bound the answer if the allowable is changed.
% frame2 strength-gated topology search (17 Nov 2026): every subset of 9 pool items on F04F + R05A, each SIZED with gusset credit
% (bfeSizeLoopG: FS T 3.2.4 welded 180 MPa, / 1.5 recurring, / 1.15 rare; chain loop closed inside engine + carrier plates).
% Fixed: USIS 386, D19, CT brace, diffLat c, top X (BX carries the front damper bracket), engine mounts (placeholders).
% Objective: pts = 8.8e-3 (min(K,1000) - 749) + 5.3e-3 max(K - 1000, 0) - 1.27 (tube + gussets at one per hot end).
r = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(r); setup; addpath(fullfile(r,'runs','_dev','frame')); addpath(fullfile(r,'runs','_dev','frame2'),'-begin');
Q0 = load(fullfile(r,'runs','_dev','frame2','strength_pool_inputs.mat')); I5 = Q0.I5; car5 = Q0.car5; LC5 = Q0.LC5; mounts = Q0.mounts; G = Q0.G; HX = Q0.HX;
b = struct('brace','CT','frontBay','D19','usisZ',386,'diffLat','c');
b.extraNodes = struct('EA',G(1,:),'EB',G(2,:),'EC',G(3,:),'ED',G(4,:),'HX',HX); b.extraCentre = {'EA','EB','EC','ED','HX'};
items = {'floorX','floorXbb','bhDiag','FHX','F1x','F7x','PTx','sisXN','cockpitFloorX'}; nI = numel(items);
xm = struct('FHX', {{'F7','HX','y','strength','N','FH-plane X, upper half'; 'HX','F1_','y','strength','N','FH-plane X, lower half'}}, 'F7x', {{'F7','F7_','n','strength','N','FLRAI lateral'}});
rows = cell(2^nI, 9); t0 = tic;
for ib = 0:2^nI - 1
    on = logical(bitget(ib, 1:nI)); o = b; o.pool = {'topX'}; o.extraMembers = mounts;
    for k = find(on), if isfield(xm, items{k}), o.extraMembers = [o.extraMembers; xm.(items{k})]; else, o.pool{end + 1} = items{k}; end, end
    try
        M0 = bfeModelR3(I5.S, I5.hpF, I5.hpR, o); [Ms, Qs, h] = bfeSizeLoopG(I5, car5, M0, LC5, struct('chain', false, 'Sy', 305));
        Rk = bfeR3Solve(Ms, I5.S, struct('clear', false)); K = Rk.K; mt = h(end, 6); mg = h(end, 7) / 2;
        pts = 8.8e-3 * (min(K, 1000) - 749) + 5.3e-3 * max(K - 1000, 0) - 1.27 * (mt + mg);
        rows(ib + 1, :) = {strjoin(items(on), '+'), h(end, 4), K, mt, mg, pts, h(1, 6), size(h, 1), sum(struct2array(Rk.views))};
    catch err
        rows(ib + 1, :) = {strjoin(items(on), '+'), NaN, NaN, NaN, NaN, -Inf, NaN, 0, NaN};
    end
end
T = cell2table(rows, 'VariableNames', {'set', 'fail', 'K', 'tube_kg', 'gusset_kg', 'pts', 'classTube_kg', 'passes', 'mech'}); T = sortrows(T, 'pts', 'descend'); el = toc(t0);
save(fullfile(r,'runs','_dev','frame2','strength_subset_search_Sy305.mat'), 'T', 'el', 'items'); fprintf('%d sets in %.0f s\n', height(T), el); disp(T(1:12, :));
