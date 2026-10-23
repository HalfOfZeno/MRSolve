function [need, info] = hairpinSteerNeed(wheelbase_mm, trackFront_mm, overallWidth_mm, margin_deg)
%HAIRPINSTEERNEED Outer-wheel road steer the car needs for the D.11.1.1.d
% hairpin (9 m minimum OUTSIDE diameter of the turn). The outermost point of
% the car (half the overall width from the centreline) runs on the 4.5 m
% circle, so the outer front wheel centre runs (overallWidth - trackFront)/2
% inside it; with the turn centre on the rear-axle line (no slip angles) the
% outer wheel's steer for that circle is asin(L / R_of). A margin covers the
% slip angles at hairpin speed (~0.7 g x ~1 deg/g understeer).
%
%   [need, info] = hairpinSteerNeed(wheelbase_mm, trackFront_mm, overallWidth_mm)
%   [...] = hairpinSteerNeed(..., margin_deg)     default 1 deg
%   info.outerNoSlip_deg, info.innerAckermann_deg (what the INNER wheel needs
%   at 100 % Ackermann), info.Rof_mm
% v6 (1535 / 1220 / 1430 mm): outer 20.5 deg (+1 margin), inner 27.8 deg.
% The suite's "steer authority" numbers are the OUTER wheel's angle (the
% left wheel toed IN at full lock), not the inner (2026-10-05 review fix).
if nargin < 4 || isempty(margin_deg), margin_deg = 1; end
Rof = 4500 - (overallWidth_mm - trackFront_mm) / 2;
outer = asind(wheelbase_mm / Rof);
need = outer + margin_deg;
Rir = sqrt(Rof^2 - wheelbase_mm^2) - trackFront_mm;
info = struct('Rof_mm', Rof, 'outerNoSlip_deg', outer, 'innerAckermann_deg', atand(wheelbase_mm / Rir), 'margin_deg', margin_deg);
end
