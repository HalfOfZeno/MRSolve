% front actuation concepts, round 2 (17 Nov 2026): seeds with the damper arm across the damper axis (local_seed), 300 random
% seeds per concept, feasSeed (SQP min worst row) on the best 8. Concepts:
%  B1 push, rocker PU, damper eye on the front-box top-X crossing with the top X re-routed BT -> F8_ (crossing ~(-221,0,427))
%  B0 push, rocker PU, damper eye on today's top-X crossing BX (BT -> PU_, ~(-383,0,414)), 265 mm from PU
%  C1 push, rocker PU, damper eye on PL (vertical along the side)    C2 pull, rocker PL, damper eye on PU
r = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(r); setup; run(fullfile(r, 'runs', '_dev', 'hosts8', 'env_front.m')); addpath(fullfile(r, 'runs', '_dev', 'hosts8'), '-begin');
QA = load(fullfile(r, 'runs', '_cache', 'corners', '6de59e16a8394117.mat')); hpPush = QA.out.hp.front; load(fullfile(r, 'runs', '_dev', 'hosts8', 'hmB.mat'), 'hmB');
cP = hpToCorner(Z.hpSeedF, rpF, 'front'); cH = hpToCorner(hpPush, rpF, 'front'); hm0 = rpF.hostModel;
mkrp = @(hm, pv, dm) setfield(rpF, 'hostModel', setfield(hm, 'hosts', struct('pivot', {{pv}}, 'damper', {{dm}})));
N0 = hostNodeModel(cH, hm0); NB = hostNodeModel(cH, hmB);
hmX = hm0; hmX.tabDamper = [17.1 40]; hmX.tabDamperNodes = {'BX'};   % user 17 Nov: gusseted damper bracket at BX up to 40 mm
cfg = {'B0', cH, mkrp(hm0, 'PU', 'BX'), N0.PU, N0.BX, [0 14 -33; 0 14 33; 0 20 0; 0 14 -45], hpPush;
       'B0x', cH, mkrp(hmX, 'PU', 'BX'), N0.PU, N0.BX, [0 14 -33; 0 14 33; 0 20 0; 0 14 -45; 0 14 45], hpPush;
       'B1', cH, mkrp(hmB, 'PU', 'BX'), NB.PU, NB.BX, [0 14 -33; 0 14 33; 0 20 0], hpPush;
       'C1', cH, mkrp(hm0, 'PU', 'PL'), N0.PU, N0.PL, [0 -30 0; 0 -25 15; 0 -25 -15], hpPush};
out = struct();
for q = 1:size(cfg, 1)
  [nm, c0, rp, node, enode, eoff, hp0] = cfg{q, :}; O = c0.pushrod.outer; rng(q); S0 = {}; W0 = [];
  for k = 1:600
    piv = node + [0 -30 0] + (rand(1, 3) - 0.5) .* [40 30 40]; E = enode + eoff(randi(size(eoff, 1)), :) + (rand(1, 3) - 0.5) .* [20 10 20];
    cs0 = local_seed(c0, piv, E, 60 + 40 * rand, 40 + 50 * rand, sign(rand - 0.5), sign(rand - 0.5), O, 180 + 10 * rand);
    [d0, g0] = evaluateActuationR(cs0, rp); if ~(d0.motionRatio > 0.5), continue, end; S0{end + 1} = cs0; W0(end + 1) = max(g0);
  end
  [ws, ord] = sort(W0); fprintf('%s: %d seeds MR > 0.5, best %s\n', nm, numel(W0), mat2str(round(ws(1:min(8, end)), 1))); bestG = inf; cb = []; db = []; gb = [];
  for k = ord(1:min(10, end))
    t0 = tic; [c1, gm] = feasSeed(S0{k}, rp, 'front', 'actuation', 15000); [d1, g1] = evaluateActuationR(c1, rp);
    fprintf('  %s %.2f -> %.3f (%.0f s) rows %s MR %.3f trav %.1f koC %.1f tube %.1f hwP %.2f hwD %.2f trans %.1f\n', nm, W0(k), gm, toc(t0), mat2str(find(g1 > 0).'), d1.motionRatio, d1.usableTravel, d1.keepOutCloudG, d1.tubeClearanceG, d1.hostWindowPivot, d1.hostWindowDamper, d1.transmissionAngleMin_deg);
    if gm < bestG, bestG = gm; cb = c1; db = d1; gb = g1; end
  end
  if ~isempty(cb), out.(nm) = struct('c', cb, 'gmax', bestG, 'd', db, 'g', gb, 'hp', cornerToHp(cb, hp0)); end
  save(fullfile(r, 'runs', '_dev', 'hosts8', 'front_concepts_r4.mat'), 'out');
end
