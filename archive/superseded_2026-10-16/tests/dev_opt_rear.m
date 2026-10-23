cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/opt_rear1.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
car = carDerive(carDefault(), 'standard'); vp = carToVp(car); [~, hpR] = carHardpoints(car);
[c0, d0] = computeCornerDesignTargets(car.derived.sweepRear, 'rear', vp, struct('hp', hpR, 'oppositeMotionRatio', car.derived.motionRatioFront));
lg(sprintf('baseline cost %.2f: bumpSteer %.3f (score %.1f) camber %.1f rc %.1f rcMig %.1f mr %.1f bal %.1f anti %.1f (anti-squat %.0f %%)', c0, d0.bumpSteerDegPerMm, d0.scoreBumpSteer, d0.scoreCamber, d0.scoreRC, d0.scoreRCMigration, d0.scoreMR, d0.scoreBalance, d0.scoreAntiGeo, d0.antiGeoPct));
t0 = tic;
[car2, r] = optimizeCorner(car, 'rear', struct('swarmSize', 30, 'swarmIters', 30, 'rng', 2, 'progress', @(m) writelines(string(m), logf, 'WriteMode', 'append')));
d = r.diag;
lg(sprintf('RESULT %.0f s: cost %.2f -> %.2f | bumpSteer %.3f -> %.3f | anti-squat %.0f -> %.0f %% | rules %d feasible %d', toc(t0), c0, r.cost, d0.bumpSteerDegPerMm, d.bumpSteerDegPerMm, d0.antiGeoPct, d.antiGeoPct, r.rules.allPass, d.feasible));
lg(sprintf('scores: camber %.1f rc %.1f rcMig %.1f mr %.1f prog %.1f scrub %.1f caster %.1f kpi %.1f bal %.1f anti %.1f bump %.1f', d.scoreCamber, d.scoreRC, d.scoreRCMigration, d.scoreMR, d.scoreProgressivity, d.scoreScrub, d.scoreCaster, d.scoreKPI, d.scoreBalance, d.scoreAntiGeo, d.scoreBumpSteer));
hp = r.hp; lg(sprintf('tie inner %s -> %s ; tie outer %s -> %s', mat2str(hpR.tie.inner0, 5), mat2str(hp.tie.inner0, 5), mat2str(hpR.tie.outer0, 5), mat2str(hp.tie.outer0, 5)));
lg(sprintf('UBJ %s -> %s ; LBJ %s -> %s', mat2str(hpR.upper.ballJoint0, 5), mat2str(hp.upper.ballJoint0, 5), mat2str(hpR.lower.ballJoint0, 5), mat2str(hp.lower.ballJoint0, 5)));
save('tests/results/opt_rear1_result.mat', 'car2', 'r', 'c0', 'd0');
c2 = carDerive(car2, 'standard'); veh = build_vehicle(c2); M = transientBuildModel(c2, veh); M.useMex = transientMexOk(M);
m15 = yawMomentDiagram(c2, 15, struct('veh', veh, 'M', M));
lg(sprintf('rear-optimized car @15: K %.2f deg/g (was -2.06), trimmed limit %.3f g, static margin %.0f', m15.understeerGradient_degPerG, m15.ayMaxTrim_g, m15.stabilityMoment_NmPerDeg));
% both corners: front from the 140 mm run + this rear
S = load('tests/results/opt_front3_run2.mat'); cF = S.car2; cF.geometry.hpRear = car2.geometry.hpRear;
c3 = carDerive(cF, 'standard'); veh = build_vehicle(c3); M = transientBuildModel(c3, veh); M.useMex = transientMexOk(M);
m15 = yawMomentDiagram(c3, 15, struct('veh', veh, 'M', M)); m20 = yawMomentDiagram(c3, 20, struct('veh', veh, 'M', M, 'beta_deg', -8:2:8));
lg(sprintf('front(140 mm)+rear optimized @15: K %.2f deg/g, limit %.3f g, static margin %.0f; @20 static margin %.0f', m15.understeerGradient_degPerG, m15.ayMaxTrim_g, m15.stabilityMoment_NmPerDeg, m20.stabilityMoment_NmPerDeg));
save('tests/results/opt_both_car.mat', 'c3');
catch ME
lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
