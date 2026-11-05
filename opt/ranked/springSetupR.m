function s = springSetupR(rp, axle, mr)
%SPRINGSETUPR Wheel rate needed for the target ride frequency, the Ohlins
% catalogue spring that gives it at motion ratio mr (damper / wheel), and
% the resulting ride frequency. Tyre rate in series is neglected.
i = 1 + strcmp(axle, 'rear');
axleShare = [rp.frontWeightFraction, 1 - rp.frontWeightFraction];
sprung = rp.mass * axleShare(i) / 2 - rp.unsprungMassCorner;
s.wheelRate = sprung * (2*pi*rp.targetRideFreqHz(i))^2 / 1e3;
wr = getfield_or(rp, 'targetWheelRate', []);   % explicit wheel-rate target overrides the frequency (rankedParams)
if numel(wr) == 2 && all(isfinite(wr)), s.wheelRate = wr(i); end
catalog = rp.springRatesLbIn * 0.175127;
[~, k] = min(abs(catalog - s.wheelRate / mr^2));
s.springLbIn = rp.springRatesLbIn(k);
s.springRate = catalog(k);
s.rideFreq = sqrt(s.springRate * mr^2 * 1e3 / sprung) / (2*pi);
end
