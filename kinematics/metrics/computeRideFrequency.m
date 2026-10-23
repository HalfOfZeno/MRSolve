function fHz = computeRideFrequency(wheelRate, sprungMassPerCorner, tireRate)
%COMPUTERIDEFREQUENCY Undamped natural (ride) frequency of one corner,
%   treated as a single-DOF spring-mass system: f = (1/2*pi) * sqrt(k/m).
%   wheelRate in N/mm (converted to N/m internally), sprungMassPerCorner in
%   kg. Vectorised in wheelRate for a sweep's wheel-rate-vs-travel curve.
%
%   fHz = computeRideFrequency(wheelRate, sprungMassPerCorner, tireRate)
%   also puts the tyre's vertical rate [N/mm] in SERIES with the wheel
%   rate: k_ride = k_wheel*k_tyre/(k_wheel + k_tyre) -- the sprung mass
%   sits on both springs (added 2026-09-24, solver code review S12).
%   Omit tireRate (or pass Inf) for the rigid-tyre value.
%
%   WHY THIS MATTERS: ride frequency (not spring rate directly) is the
%   number FSAE teams actually target when picking springs, because it is
%   what determines how the car responds to bumps/kerbs relative to its own
%   mass - a stiffer spring on a heavier car can have the SAME ride
%   frequency as a softer spring on a lighter one. Typical FSAE front ride
%   frequencies run roughly 2-3.5 Hz (stiffer than a road car, softer than
%   an F1 car), usually rear slightly higher than front (by ~10-20%) to
%   keep the car's pitch response settling in the right phase relationship;
%   those are rule-of-thumb ranges, not a requirement this tool checks.
if nargin >= 3 && ~isempty(tireRate) && isfinite(tireRate)
    wheelRate = wheelRate .* tireRate ./ (wheelRate + tireRate);   % springs in series
end
kNpm = wheelRate * 1000;
fHz = (1 ./ (2*pi)) .* sqrt(kNpm ./ sprungMassPerCorner);
end
