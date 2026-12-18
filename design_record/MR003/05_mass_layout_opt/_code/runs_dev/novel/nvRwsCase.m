% nvRwsCase.m - SCRIPT (runs/_dev/novel, 20 Nov 2026): one rear-wheel-steer case; needs carB, NV, rwsGain in the workspace.
% delta_rear = rwsGain x delta_front, clamped at 6 deg (FS 2027 T 2.8.11). The model carries extra fields, so a non-zero
% gain runs on the MATLAB path (shadow transientDerivs hook). Trimmed MMM limit at three calibration speeds + step steer;
% scoring-convention car (rigid links, bars [700 125]).
c = carB; c.structure.compliance.model = 'rigid'; c.setup.arbFront_NmPerDeg = 700; c.setup.arbRear_NmPerDeg = 125;
if rwsGain ~= 0, c.novel.rearSteerGain = rwsGain; c.novel.rearSteerMax_deg = 6; end
s = struct('gain', rwsGain); t0 = tic;
for V = [8.7 12.9 20.4]
    mt = yawMomentDiagram(c, V, mmdOneSided(c, V)); s.(sprintf('ay%d', round(10 * V))) = mt.ayMaxTrim_g; s.(sprintf('dl%d', round(10 * V))) = mt.limitPoint.delta_deg; s.(sprintf('bl%d', round(10 * V))) = mt.limitPoint.beta_deg; s.(sprintf('si%d', round(10 * V))) = mt.stabilityIndexAtLimit;
    fprintf('RWS gain %+.2f V %.1f: trimmed ay %.4f g at front steer %+.2f deg, beta %+.2f deg, limit dN/dbeta %+.0f | %.0f s\n', rwsGain, V, mt.ayMaxTrim_g, mt.limitPoint.delta_deg, mt.limitPoint.beta_deg, mt.stabilityIndexAtLimit, toc(t0));
end
try
    a = maneuverStepSteer(c, 15, 0.4);
    fprintf('RWS gain %+.2f step 0.4 g @15: steer %.2f deg, yaw t90 %.3f s, ay t90 %.3f s, overshoot %.1f %%, beta %.2f deg, gain %.2f 1/s | %.0f s\n', rwsGain, a.delta_deg, a.responseTime_s, a.ayResponseTime_s, a.rOvershoot_pct, a.betaSS_deg, a.yawGain_degps_per_deg, toc(t0));
    s.step = a;
catch e, fprintf('step steer: %s\n', getReport(e, 'basic')); end
save(fullfile(NV, sprintf('n008_rws_%+03d.mat', round(100 * rwsGain))), 's');
