% dev_ranked_quick: syntax + behaviour check of opt/ranked (8 Oct 2026)
setup;
fid = fopen(fullfile(fileparts(mfilename('fullpath')), 'out', 'dev_ranked_quick.txt'), 'w');
log = @(varargin) fprintf(fid, [varargin{1} '\n'], varargin{2:end});
try
    car = carDerive(carDefault()); rp = rankedParams(car);
    [hpF, hpR] = carHardpoints(car);
    for c = {hpF, hpR}
        hp = c{1}; d = deriveCornerGeometry(hp);
        corner = hpToCorner(hp, rp, hp.corner);
        th = [-12 -5 0 5 12];
        pose = solveCornerR(corner, deg2rad(th), 0);
        for i = 1:5
            [p, f] = solveCornerPose(hp, d, th(i), 0);
            [~, L, ok] = solveBellcrank(hp, d, getPushrodInboardPoint(hp, p));
            log('%s th %3d  conv %d valid %d  dUBJ %.2e dTRO %.2e dWC %.2e  L %.4f vs %.4f', hp.corner, th(i), f.converged, pose.valid(i), ...
                norm(pose.UBJ(i,:) - p.UBJ(:)'), norm(pose.TRO(i,:) - p.TRO(:)'), norm(pose.WC(i,:) - p.wheelCenter(:)'), pose.damperLength(i), L);
        end
        [dm, g] = evaluateCornerR(corner, rp);
        log('%s v6 metrics: rc %.1f mig %.2f rollCam %.3f bumpSteer %.4f heaveCam %.2f caster %.2f kpi %.2f scrub %.1f trail %.1f anti %.1f kp %.0f apex %.1f/%.1f incl %.1f/%.1f tyreCl %.1f gnd %.1f', ...
            hp.corner, dm.rcHeight, dm.rcMigration, dm.rollCamber, dm.bumpSteer, dm.heaveCamber, dm.caster, dm.kpi, dm.scrub, dm.trail, dm.anti, dm.kingpinLength, dm.apex, dm.pivotInclination, dm.tyreClearance, dm.groundClearance);
        if isfield(dm, 'ackermann'), log('   ackermann %.1f outerLock %.1f innerLock %.1f', dm.ackermann, dm.outerLock, dm.innerLock); end
        log('   g > 0: %s', mat2str(find(g > 0)'));
        [da, ga] = evaluateActuationR(corner, rp);
        log('   actuation: mr %.3f prog %.3f usable %.1f droop %.1f bump %.1f sweep %.1f  g>0: %s', da.motionRatio, da.progression, da.usableTravel, da.droop, da.bump, da.rockerSweep, mat2str(find(ga > 0)'));
        s = seedCornerR(rp, hp.corner); s.wheel.center = hp.wheel.center0(:)';
        [ds, gs] = evaluateCornerR(s, rp);
        log('%s seed: rc %.1f rollCam %.3f bumpSteer %.4f caster %.2f kpi %.2f scrub %.1f trail %.1f anti %.1f kp %.0f apex %.1f/%.1f  g>0: %s', ...
            hp.corner, ds.rcHeight, ds.rollCamber, ds.bumpSteer, ds.caster, ds.kpi, ds.scrub, ds.trail, ds.anti, ds.kingpinLength, ds.apex, mat2str(find(gs > 0)'));
        t = tic; for k = 1:20, evaluateCornerR(s, rp); end; log('   evaluateCornerR: %.1f ms', 1000 * toc(t) / 20);
    end
    [T, src] = rankedTargets(car, '');
    log('targets (%s): front %s | act mr %.3f ; rear %s', src, strjoin({T.front.corner.metric}, ','), T.front.actuation(1).target, strjoin({T.rear.corner.metric}, ','));
    sp = springSetupR(rp, 'front', 1); log('spring front mr1: wheelRate %.2f N/mm -> %d lb/in, %.2f Hz', sp.wheelRate, sp.springLbIn, sp.rideFreq);
    rs = rollSetupR(rp, [0.8 0.9], [30 60], 0.56, 0.8); log('rollSetup: K %.0f/%.0f arb %.0f/%.0f lltd %.2f grad %.2f', rs.rollStiffness, rs.arb, rs.lltd, rs.rollGradient);
catch ME
    log('ERROR: %s', getReport(ME, 'extended', 'hyperlinks', 'off'));
end
fclose(fid);
