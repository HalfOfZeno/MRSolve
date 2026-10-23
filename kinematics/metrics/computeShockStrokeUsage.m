function report = computeShockStrokeUsage(damperLengthVec, strokeMax, wheelTravelVec, vp)
%COMPUTESHOCKSTROKEUSAGE Damper stroke vs. wheel travel: how much wheel
%   travel the physical shock actually permits from ride height, and whether
%   the design travel window needs more stroke than the shock has.
%
%   report = computeShockStrokeUsage(damperLengthVec, strokeMax, wheelTravelVec, vp)
%
%   damperLengthVec : damper length along a corner sweep [mm] (NaN where not
%                     converged), e.g. sweep.damperLength
%   strokeMax       : shock's total available stroke [mm] (vp.shockStrokeMax)
%   wheelTravelVec  : wheel-centre travel at the same sweep steps [mm]
%                     (sweep.wheelTravel, 0 = ride height)
%   vp              : vehicleParams() - uses
%                     vp.shockRideHeightCompressionFrac (fraction of the
%                     stroke already compressed at ride height, driver
%                     seated - PLACEHOLDER) and vp.designWheelTravelMm
%                     ([droop bump] design window, e.g. [-25 25] - PLACEHOLDER)
%
%   report.usableBumpMm / usableDroopMm / usableTotalMm : wheel travel from
%       ride height until the damper runs out of compression / extension.
%       usableTotalMm is what FSAE Rules 2027 V1.0 V.3.1.1 ("usable minimum
%       wheel travel of 50 mm, with a driver seated") should be checked on.
%   report.usedStrokeMm, utilizationPct, exceedsLimit : damper stroke needed
%       to cover vp.designWheelTravelMm, vs. what is available in each
%       direction from ride height.
%   report.sweepStrokeMm : damper-length range over the WHOLE sweep passed
%       in (the old, informational-only number).
%
%   REWORKED 2026-09-24 (solver code review findings S5/S8): this used to
%   compare the damper-length range over the whole +-25 deg thetaL demo
%   sweep (about 257 mm of front wheel travel, far beyond any real travel)
%   against the stroke, so it always reported "EXCEEDS AVAILABLE STROKE",
%   and the V.3.1.1 check used that same sweep range as "usable travel",
%   so it could never fail. Two-argument calls still return the old
%   sweep-range numbers (usable* fields are then NaN).
report = struct();
report.strokeMaxMm = strokeMax;
valid = ~isnan(damperLengthVec);
if any(valid)
    report.sweepStrokeMm = max(damperLengthVec(valid)) - min(damperLengthVec(valid));
else
    report.sweepStrokeMm = NaN;
end
report.usableBumpMm = NaN; report.usableDroopMm = NaN; report.usableTotalMm = NaN;

if nargin < 4
    % legacy behaviour (sweep range only)
    report.usedStrokeMm = report.sweepStrokeMm;
    report.utilizationPct = 100 * report.usedStrokeMm / strokeMax;
    report.exceedsLimit = report.usedStrokeMm > strokeMax;
    return;
end

ok = valid & ~isnan(wheelTravelVec);
t = wheelTravelVec(ok); L = damperLengthVec(ok);
report.usedStrokeMm = NaN; report.utilizationPct = NaN; report.exceedsLimit = false;
if numel(t) < 3
    return;
end
[t, order] = sort(t); L = L(order);
[t, u] = unique(t); L = L(u);
if t(1) > 0 || t(end) < 0
    return;   % sweep does not bracket ride height
end
L0 = interp1(t, L, 0, 'linear');
shorten = L0 - L;                       % damper shortening vs ride height (+ = compressed further)
f = vp.shockRideHeightCompressionFrac;
shortenAvail  = (1 - f) * strokeMax;    % compression left from ride height (driver seated)
lengthenAvail = f * strokeMax;          % extension left from ride height
iUp = find(t >= 0); iDn = flip(find(t <= 0));
% walk outward from ride height until either stroke end is reached; works
% whether the linkage shortens or lengthens the damper in bump
report.usableBumpMm  = walkLimit(t(iUp),  shorten(iUp), shortenAvail, lengthenAvail);
report.usableDroopMm = walkLimit(-t(iDn), shorten(iDn), shortenAvail, lengthenAvail);
report.usableTotalMm = report.usableBumpMm + report.usableDroopMm;

win = vp.designWheelTravelMm;           % [droop bump], e.g. [-25 25]
dB = interp1(t, shorten, win(2), 'linear', NaN);
dD = interp1(t, shorten, win(1), 'linear', NaN);
report.usedStrokeMm = abs(dB - dD);
report.utilizationPct = 100 * report.usedStrokeMm / strokeMax;
report.exceedsLimit = any(isnan([dB dD])) || max(dB, dD) > shortenAvail || -min(dB, dD) > lengthenAvail;
report.shortenAvailMm  = shortenAvail;
report.lengthenAvailMm = lengthenAvail;
end

function tLim = walkLimit(tt, dd, shortenAvail, lengthenAvail)
% tt: |travel| ascending from 0 outward; dd: damper shortening at those
% points. Return |travel| where the damper first hits either stroke end
% (linear interpolation), or the last converged point if it never does.
tLim = tt(end);
for k = 2:numel(tt)
    over = dd(k) - shortenAvail;          % > 0: past full compression
    under = -dd(k) - lengthenAvail;       % > 0: past full extension
    if over >= 0 || under >= 0
        if over >= 0
            a = dd(k-1); b = dd(k); lim = shortenAvail;
        else
            a = -dd(k-1); b = -dd(k); lim = lengthenAvail;
        end
        tLim = tt(k-1) + (lim - a) * (tt(k) - tt(k-1)) / max(b - a, eps);
        return;
    end
end
end
