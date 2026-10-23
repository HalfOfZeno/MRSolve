cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/opt_front5.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
car = carDerive(carDefault(), 'standard'); vp = carToVp(car); [hpF, ~] = carHardpoints(car);
[c0, d0] = computeCornerDesignTargets(car.derived.sweepFront, 'front', vp, struct('hp', hpF));
lg(sprintf('baseline cost %.2f: bumpSteer %.3f (score %.1f) outer steer %.1f / inner %.1f (score %.1f) camber %.1f rc %.1f mr %.1f bal %.1f anti %.1f', c0, d0.bumpSteerDegPerMm, d0.scoreBumpSteer, d0.maxSteerOuterDeg, d0.maxSteerInnerDeg, d0.scoreSteer, d0.scoreCamber, d0.scoreRC, d0.scoreMR, d0.scoreBalance, d0.scoreAntiGeo));
t0 = tic;
runs = {struct('rackTravelMm', 140)};
for ir = 1:numel(runs)
lg(sprintf('=== run %d: rack travel %s mm ===', ir, mat2str(runs{ir}.rackTravelMm)));
t0 = tic;
[car2, r] = optimizeCorner(car, 'front', struct('swarmSize', 40, 'swarmIters', 40, 'rng', 3, 'rackTravelMm', runs{ir}.rackTravelMm, 'progress', @(m) writelines(string(m), logf, 'WriteMode', 'append')));
d = r.diag;
lg(sprintf('steer: OUTER %.1f / inner %.1f deg using %.0f mm of rack (full lock converged %d); %.0f mm lock-to-lock needed for the %.1f deg target; constraints ok %d (max margin %.2f)', d.maxSteerOuterDeg, d.maxSteerInnerDeg, d.rackTravelUsed_mm, d.steerFullLockConverged, d.rackTravelForTarget_mm, kinematicTargets('front', carToVp(car)).maxSteerOuterMin_deg, r.constraintsOk, max(r.constraintMargins)));
lg(sprintf('RESULT %.0f s: cost %.2f -> %.2f | bumpSteer %.3f -> %.3f | steer %.1f -> %.1f | rules %d feasible %d', toc(t0), c0, r.cost, d0.bumpSteerDegPerMm, d.bumpSteerDegPerMm, d0.maxSteerOuterDeg, d.maxSteerOuterDeg, r.rules.allPass, d.feasible));
lg(sprintf('scores: camber %.1f rc %.1f rcMig %.1f mr %.1f prog %.1f scrub %.1f caster %.1f kpi %.1f bal %.1f anti %.1f bump %.1f steer %.1f ackermann %.1f (%.0f %% at full lock)', d.scoreCamber, d.scoreRC, d.scoreRCMigration, d.scoreMR, d.scoreProgressivity, d.scoreScrub, d.scoreCaster, d.scoreKPI, d.scoreBalance, d.scoreAntiGeo, d.scoreBumpSteer, d.scoreSteer, d.scoreAckermann, d.ackermannPct_fullLock));
hp = r.hp; lg(sprintf('tie inner %s -> %s ; tie outer %s -> %s', mat2str(hpF.tie.inner0, 5), mat2str(hp.tie.inner0, 5), mat2str(hpF.tie.outer0, 5), mat2str(hp.tie.outer0, 5)));
lg(sprintf('UBJ %s -> %s ; LBJ %s -> %s', mat2str(hpF.upper.ballJoint0, 5), mat2str(hp.upper.ballJoint0, 5), mat2str(hpF.lower.ballJoint0, 5), mat2str(hp.lower.ballJoint0, 5)));
car2.steering.rackTravel_mm = runs{ir}.rackTravelMm; save(sprintf('tests/results/opt_front5_run%d.mat', ir), 'car2', 'r', 'c0', 'd0');
c2 = carDerive(car2, 'standard'); veh = build_vehicle(c2); M = transientBuildModel(c2, veh); M.useMex = transientMexOk(M);
m15 = yawMomentDiagram(c2, 15, struct('veh', veh, 'M', M));
lg(sprintf('optimized car @15: K %.2f deg/g (was -2.06), trimmed limit %.3f g, static margin %.0f', m15.understeerGradient_degPerG, m15.ayMaxTrim_g, m15.stabilityMoment_NmPerDeg));
% combine with the optimized rear (opt_rear1_result.mat) for the whole-car run
S = load('tests/results/opt_rear1_result.mat'); c3 = car2; c3.geometry.hpRear = S.car2.geometry.hpRear; c3.steering.rackTravel_mm = 140;
c3d = carDerive(c3, 'standard'); veh = build_vehicle(c3d); M = transientBuildModel(c3d, veh); M.useMex = transientMexOk(M);
m15 = yawMomentDiagram(c3d, 15, struct('veh', veh, 'M', M)); m20 = yawMomentDiagram(c3d, 20, struct('veh', veh, 'M', M, 'beta_deg', -8:2:8));
lg(sprintf('front(140, Ackermann band)+rear @15: K %.2f deg/g, limit %.3f g, static margin %.0f; @20 static margin %.0f; outer steer %.1f inner %.1f', m15.understeerGradient_degPerG, m15.ayMaxTrim_g, m15.stabilityMoment_NmPerDeg, m20.stabilityMoment_NmPerDeg, c3d.derived.maxSteerOuter_deg, c3d.derived.maxSteerInner_deg));
save('tests/results/opt_both_car2.mat', 'c3');
end
catch ME
lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
