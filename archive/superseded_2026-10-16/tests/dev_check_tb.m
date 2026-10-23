cd('C:\Users\yoges\Documents\FSAE_SimSuite'); clear functions; setup;
logf = 'tests/results/check_tb.txt'; fid = fopen(logf, 'w'); fprintf(fid, 'start %s\n', char(datetime('now'))); fclose(fid);
lg = @(s) writelines(string(s), logf, 'WriteMode', 'append');
try
S = load('tests/results/opt_both_car.mat'); c3 = S.c3; c3.steering.rackTravel_mm = 140;
S2 = load('tests/results/opt_car1_result.mat'); c4 = S2.car2;
cars = {carDefault(), c3, c4}; names = {'v6', 'geomOpt', 'geomOpt+setup+dampers'};
for k = 1:3
    c = carDerive(cars{k}, 'standard'); veh = build_vehicle(c); ggv = build_ggv(veh, c.sim.V_grid_mps);
    M = transientBuildModel(c, veh); M.useMex = transientMexOk(M);
    tb = maneuverTrailBrake(c, 12, struct('veh', veh, 'M', M, 'ggv', ggv, 'findLateLimit', true));
    lg(sprintf('%-22s overshoot %.1f %% | rear margin %.3f | pathErrMax %.2f m | spun %d | lateLimit %.2f m | verdict %s | maxSteer %.1f deg (rack limit %.1f) | overlap %.2f s', names{k}, tb.rOvershoot_pct, tb.stabilityIndex, tb.pathErrorMax_m, tb.spun, tb.lateLimit_m, tb.verdict, tb.steerPeak_deg, tb.rackSteerLimit_deg, tb.overlap_s));
    sl = maneuverSlalom(c, 13, 9.14, struct('veh', veh, 'M', M, 'ggv', ggv));
    ss = maneuverStepSteer(c, 15, 0.6, struct('veh', veh, 'M', M, 'ggv', ggv));
    lg(sprintf('%-22s slalom pathRms %.3f m phase %.1f deg spun %d | step overshoot %.1f %% settle %.2f s zeta %.2f', names{k}, sl.pathErrorRms_m, sl.yawPhaseLag_deg, sl.spun, ss.rOvershoot_pct, ss.settlingTime_s, ss.dampingRatio));
end
catch ME
lg(['ERROR: ' ME.message]); for k = 1:numel(ME.stack), lg(sprintf('  %s line %d', ME.stack(k).name, ME.stack(k).line)); end
end
lg(['DONE ' char(datetime('now'))]);
