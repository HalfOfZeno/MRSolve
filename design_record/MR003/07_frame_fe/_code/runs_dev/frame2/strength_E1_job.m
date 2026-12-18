% strength job 1 (17 Nov 2026): r4 candidate + engine-mount concept E1 (front stubs from M8; rear: boss -> diff carrier top node
% + boss -> CU), MR003A car (F04F + R04C). Output runs/_dev/frame2/strength_E1.mat
r = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(r); setup; addpath(fullfile(r,'runs','_dev','frame')); addpath(fullfile(r,'runs','_dev','frame2'),'-begin');
Q0 = load(fullfile(r,'runs','_dev','hosts8','frame_I_MR003A.mat')); I = Q0.I; A = load(fullfile(r,'runs','_cache','corners','444ad889d58c6f7a.mat')); car = A.out.car;
B0 = [529.46 539.3 -51; 891.46 546.6 -44.5; 790.96 865.5 88.1; 641.96 865.5 88.1]; S = I.S;
G = [B0(:, 2) + 730.0 + S.engineShift, -(715.16 - B0(:, 1)), B0(:, 3) + 425.0]; ep = S.enginePose; pv = ep.pivot_xz; c = cosd(ep.th_deg); s = sind(ep.th_deg);
dx = G(:, 1) - pv(1); dz = G(:, 3) - pv(2); G(:, 1) = pv(1) + dx * c + dz * s; G(:, 3) = pv(2) - dx * s + dz * c + ep.dz;
o = struct('brace','CT','frontBay','D19','usisZ',386,'pool',{{'topX','floorXbb','bhDiag','cageC'}});
o.extraNodes = struct('EA', G(1, :), 'EB', G(2, :), 'EC', G(3, :), 'ED', G(4, :)); o.extraCentre = {'EA','EB','EC','ED'};
o.extraMembers = {'M8_','EA','n','mount','C','engine front right'; 'M8','EB','n','mount','C','engine front left';
    'DHa','EC','n','mount','C','engine rear left to the diff carrier'; 'DHb','ED','n','mount','C','engine rear right to the diff carrier';
    'CU','EC','n','mount','C','engine rear left to the cage'; 'CU_','ED','n','mount','C','engine rear right to the cage'};
M = bfeModelR3(I.S, I.hpF, I.hpR, o); t0 = tic; LCs = loadCases(car); tl = toc(t0);
Q = bfeStrength(M, I.S, car, struct('cases', LCs)); el = toc(t0);
save(fullfile(r,'runs','_dev','frame2','strength_E1.mat'),'Q','M','o','G','LCs','tl','el'); fprintf('loadCases %.0f s, total %.0f s, ok %d, %d cases\n', tl, el, Q.ok, numel(Q.cases)); disp(Q.table(1:25, :));
