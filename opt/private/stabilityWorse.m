function [worse, reasons] = stabilityWorse(s0, s1)
%STABILITYWORSE The one definition of "the transient re-check got worse",
% shared by optimizeSetup and optimizeCar's robustness gate.
%   s0, s1 : stability summaries (understeerGradient_degPerG,
%            staticMargin20_NmPerDeg, trailLateLimit_m, trailOvershoot_pct)
%            before and after
% A metric counts as worse when it BOTH dropped by more than the tolerance
% AND ended in the bad zone - so a car can go from K +1.5 to +0.8 deg/g (still
% understeer) but not from +0.2 to -0.6, and a car that was already at -2
% may not lose another 0.5. A NaN after (untrimmable car, failed diagram) is
% always worse. Tolerances: K 0.5 deg/g, bad zone K < -0.5; static margin at
% 20 m/s 50 N m/deg, bad zone < 0; the trail-braking late limit may shrink to
% 70 % but must not vanish; the trail-braking yaw-rate overshoot may not grow
% by more than 10 points once past 30 %. (2026-10-05 review: the first
% version used min() where max() was meant, which made the K and margin
% checks fixed floors at -1 deg/g and -50 N m/deg, and let NaN through.)
reasons = {};
K0 = getfield_or(s0, 'understeerGradient_degPerG', NaN); K1 = getfield_or(s1, 'understeerGradient_degPerG', NaN);
if ~isfinite(K1)
    reasons{end+1} = 'understeer gradient could not be evaluated after (NaN)';
elseif K1 < -0.5 && (~isfinite(K0) || K1 < K0 - 0.5)
    reasons{end+1} = sprintf('understeer gradient worsened %.2f -> %.2f deg/g', K0, K1);
end
S0 = getfield_or(s0, 'staticMargin20_NmPerDeg', NaN); S1 = getfield_or(s1, 'staticMargin20_NmPerDeg', NaN);
if ~isfinite(S1)
    reasons{end+1} = 'static stability at 20 m/s could not be evaluated after (NaN)';
elseif S1 < 0 && (~isfinite(S0) || S1 < S0 - 50)
    reasons{end+1} = sprintf('static stability at 20 m/s worsened %.0f -> %.0f N m/deg', S0, S1);
end
l0 = getfield_or(s0, 'trailLateLimit_m', NaN); l1 = getfield_or(s1, 'trailLateLimit_m', NaN);
% the late limit is bisected to 0.25 m (maneuverTrailBrake stops at hi - lo
% < 0.25 and reports lo), so a shortfall under one step is below the
% measurement's resolution: MR001 run 4 (25 Oct 2026) read 3.25 against a
% 3.325 floor with the true limit somewhere in [3.25, 3.5)
lateRes = 0.25;
if isfinite(l0) && isfinite(l1) && l1 < 0.7 * l0 - lateRes
    reasons{end+1} = sprintf('trail-braking late-brake margin worsened %.1f -> %.1f m', l0, l1);
elseif isfinite(l0) && ~isfinite(l1)
    reasons{end+1} = sprintf('trail-braking late-brake margin lost (%.1f m -> no clean entry)', l0);
end
o0 = getfield_or(s0, 'trailOvershoot_pct', NaN); o1 = getfield_or(s1, 'trailOvershoot_pct', NaN);
if isfinite(o1) && o1 > 30 && (~isfinite(o0) || o1 > o0 + 10)
    reasons{end+1} = sprintf('trail-braking yaw-rate overshoot worsened %.0f -> %.0f %%', o0, o1);
end
worse = ~isempty(reasons);
end
