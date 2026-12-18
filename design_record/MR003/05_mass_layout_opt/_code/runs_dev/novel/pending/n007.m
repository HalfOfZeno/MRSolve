% n007: what the steady-state scorer cannot price - handling / stability metrics of rear compliance steer and the third spring
% on the scoring-convention car (rigid links, scored bars [700 125]) with the suite's MMM, step steer and slalom
barsB = [700 125];
cases = {struct(), 'rigid baseline'; struct('rearToePerFy_degPerN', 0.1e-3), 'rear +0.1 deg/kN (toe-in under load)'; struct('rearToePerFy_degPerN', 0.3e-3), 'rear +0.3 deg/kN'; ...
         struct('rearToePerFy_degPerN', -0.1e-3), 'rear -0.1 deg/kN (toe-out under load)'; struct('rearToePerFy_degPerN', -0.3e-3), 'rear -0.3 deg/kN'; ...
         struct('heaveRateF_Npmm', 20, 'heaveRateR_Npmm', 20), 'third spring +20 / +20 N/mm'};
ST = cell(size(cases, 1), 1);
for j = 1:size(cases, 1)
    c = carB; c.novel = cases{j, 1}; c.structure.compliance.model = 'rigid'; c.setup.arbFront_NmPerDeg = barsB(1); c.setup.arbRear_NmPerDeg = barsB(2);
    t0 = tic; s = struct('label', cases{j, 2});
    try
        m = yawMomentDiagram(c, 12.9); s.usGrad = m.understeerGradient_degPerG; s.stabMoment = m.stabilityMoment_NmPerDeg; s.ctrlMoment = m.controlMoment_NmPerDeg;
        for V = [8.7 12.9 20.4], mt = yawMomentDiagram(c, V, mmdOneSided(c, V)); s.(sprintf('ay%d', round(10 * V))) = mt.ayMaxTrim_g; s.(sprintf('si%d', round(10 * V))) = mt.stabilityIndexAtLimit; s.(sprintf('bl%d', round(10 * V))) = mt.limitPoint.beta_deg; end
        a = maneuverStepSteer(c, 15, 0.4); s.stepResp = a.responseTime_s; s.stepOver = a.rOvershoot_pct; s.stepZeta = a.dampingRatio; s.stepGain = a.yawGain_degps_per_deg; s.stepBeta = a.betaSS_deg;
        a2 = maneuverStepSteer(c, 15, 1.2); s.step2Resp = a2.responseTime_s; s.step2Over = a2.rOvershoot_pct; s.step2Stab = a2.stabilityIndex; s.step2BetaPk = a2.betaPeak_deg;
        sl = maneuverSlalom(c, 12, 9.14, struct('findMaxSpeed', true)); s.slalomV = sl.maxSpeed_mps; s.slalomLag = sl.yawPhaseLag_deg; s.slalomBetaGrowth = sl.betaGrowth;
        fprintf('%-38s | US grad %+.3f deg/g, dN/dbeta %+.0f, dN/ddelta %+.0f N m/deg | trimmed ay %.4f %.4f %.4f g (8.7 / 12.9 / 20.4 m/s), limit dN/dbeta %+.0f %+.0f %+.0f, beta %+.2f %+.2f %+.2f\n', s.label, s.usGrad, s.stabMoment, s.ctrlMoment, s.ay87, s.ay129, s.ay204, s.si87, s.si129, s.si204, s.bl87, s.bl129, s.bl204);
        fprintf('%-38s | step 0.4 g @15: t90 %.3f s, overshoot %.1f %%, zeta %.2f, gain %.2f 1/s, beta %.2f deg | step 1.2 g: t90 %.3f s, overshoot %.1f %%, rear margin %.3f, beta pk %.2f | slalom 9.14 m: max %.2f m/s, lag %.1f deg, beta growth %.2f | %.0f s\n', ...
            s.label, s.stepResp, s.stepOver, s.stepZeta, s.stepGain, s.stepBeta, s.step2Resp, s.step2Over, s.step2Stab, s.step2BetaPk, s.slalomV, s.slalomLag, s.slalomBetaGrowth, toc(t0));
    catch e
        fprintf('%-38s | ERROR %s\n', s.label, getReport(e, 'basic'));
    end
    ST{j} = s;
end
save(fullfile(NV, 'n007_stability.mat'), 'ST');
