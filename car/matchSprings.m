function [c, info] = matchSprings(c, wheelRateTarget_Npmm)
%MATCHSPRINGS Pick the catalogue springs (car.setup.springCatalog_lbin) that give a car its target wheel rates at its OWN
% motion ratios (5 Nov 2026, MR002F scoring fix). A re-solved corner changes the motion ratio (the actuation stage
% aims at the lightest catalogue spring for rankedParams' 3.0 / 3.2 Hz), but the car kept MR002E's 250 lb/in springs:
% r21 + r11 scored with a front wheel rate of 16.5 N/mm (2.7 Hz) against MR002E's 35.6 N/mm (3.75 Hz) - a setup
% mismatch, not geometry. Springs are a setup choice like the anti-roll bars, so every corner pair is scored at the
% reference car's wheel rates.
%   [c, info] = matchSprings(c, [kwF kwR])      target wheel rates, N/mm (e.g. MR002E's derived rates)
%   info: springLbIn [F R], springRate_Npmm [F R], wheelRate_Npmm [F R] achieved, motionRatio [F R]
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
d = getfield_or(carDerive(c), 'derived', struct());
mr = abs([d.motionRatioFront, d.motionRatioRear]);
cat = getfield_or(c.setup, 'springCatalog_lbin', 250:50:750) * 0.175127;   % lb/in -> N/mm
info = struct('springLbIn', [NaN NaN], 'springRate_Npmm', [NaN NaN], 'wheelRate_Npmm', [NaN NaN], 'motionRatio', mr);
for a = 1:2
    want = wheelRateTarget_Npmm(a) / mr(a)^2;                       % spring rate for the target wheel rate (k_w = k_s MR^2)
    [~, k] = min(abs(cat - want));
    info.springRate_Npmm(a) = cat(k); info.springLbIn(a) = cat(k) / 0.175127; info.wheelRate_Npmm(a) = cat(k) * mr(a)^2;
end
c.setup.springRateFront_Npmm = info.springRate_Npmm(1); c.setup.springRateRear_Npmm = info.springRate_Npmm(2);
if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
end
