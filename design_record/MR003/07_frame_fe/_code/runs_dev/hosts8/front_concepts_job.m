% front actuation concept seeds (17 Nov 2026): hand-built seeds for two layouts, then feasSeed (SQP, min worst row)
% H = pushrod, rocker at PU, dampers forward-inward to the front-box top-X crossing BX (above the feet)
% P = pullrod, rocker at PL, dampers rearward-inward to the cockpit-floor X crossing PX, under the floor (behind the pedal box)
r = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(r); setup; run(fullfile(r, 'runs', '_dev', 'hosts8', 'env_front.m'));
QA = load(fullfile(r, 'runs', '_cache', 'corners', '6de59e16a8394117.mat')); hpPush = QA.out.hp.front;   % F04A (push)
cP = hpToCorner(Z.hpSeedF, rpF, 'front'); cH = hpToCorner(hpPush, rpF, 'front');
rpP = rpF; rpP.hostModel.hosts.pivot = {'PL'}; rpH = rpF; rpH.hostModel.hosts.pivot = {'PU'};
N = hostNodeModel(cP, rpF.hostModel); un = @(v) v / norm(v); out = struct();
cfg = {'H', cH, rpH, N.PU, N.BX + [0 16 -33]; 'P', cP, rpP, N.PL, N.PX + [0 16 -33]};
for q = 1:2
  [nm, c0, rp, node, E0] = cfg{q, :}; O = c0.pushrod.outer; rng(q); seeds = {}; worst = [];
  for k = 1:400
    piv = node + [0 -30 0] + (rand(1, 3) - 0.5) .* [50 30 50]; E = E0 + (rand(1, 3) - 0.5) .* [60 20 30];
    Ld = 60 + 35 * rand; D = piv + Ld * un(E - piv); u = un(cross(O - piv, D - piv)); if rand < 0.5, u = -u; end
    La = 40 + 50 * rand; sg = sign(rand - 0.5); Pm = piv + La * sg * un(cross(u, O - piv));
    cs0 = c0; cs0.rocker = struct('p1', piv - 25 * u, 'p2', piv + 25 * u, 'pushrod', Pm, 'damper', D); cs0.damper.chassis = E;
    [d0, g0] = evaluateActuationR(cs0, rp); if ~(d0.motionRatio > 0.5), continue, end
    seeds{end + 1} = cs0; worst(end + 1) = max(g0);
  end
  [ws, ord] = sort(worst); fprintf('%s: %d seeds with MR > 0.5, best worst rows %s\n', nm, numel(worst), mat2str(round(ws(1:min(8, end)), 1)));
  bestG = inf;
  for k = ord(1:min(8, end))
    t0 = tic; [c1, gm] = feasSeed(seeds{k}, rp, 'front', 'actuation', 15000); [d1, g1] = evaluateActuationR(c1, rp);
    fprintf('  %s seed %.2f -> %.3f (%.0f s) rows %s MR %.3f trav %.1f koC %.1f tube %.1f hwP %.2f hwD %.2f\n', nm, worst(k), gm, toc(t0), mat2str(find(g1 > 0).'), d1.motionRatio, d1.usableTravel, d1.keepOutCloudG, d1.tubeClearanceG, d1.hostWindowPivot, d1.hostWindowDamper);
    if gm < bestG, bestG = gm; cb = c1; db = d1; gb = g1; end
  end
  if q == 1, hb = cornerToHp(cb, hpPush); else, hb = cornerToHp(cb, Z.hpSeedF); end
  out.(nm) = struct('c', cb, 'gmax', bestG, 'd', db, 'g', gb, 'hp', hb);
end
save(fullfile(r, 'runs', '_dev', 'hosts8', 'front_concept_seeds.mat'), 'out');
