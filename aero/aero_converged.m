function [Fdown, Fdrag, h, cop, info] = aero_converged(veh, V, ax)
%AERO_CONVERGED Aero forces at the ride heights the car actually has at
% speed V and longitudinal acceleration ax (14 Oct 2026): the downforce
% compresses the suspension (tires/heave_travel.m, the same travel the
% camber model uses), the lower ride heights change the coefficients
% (aero/aeroMap.m), and the two are iterated to a fixed point (four
% passes; the contraction is small because the wheel rate is high).
% Without a ride-height map this is exactly aero_forces(V, veh.aero, ax).
%
%   [Fdown, Fdrag, h, cop, info] = aero_converged(veh, V, ax)
%     h    [hF hR] per element of V (mm): the converged ride heights
%     cop  the centre-of-pressure front share at those heights (same size
%          as V) - callers put it in veh.aero.CoP_front_frac so that
%          four_corner_loads and camber_to_ground split the downforce the
%          same way
%     info.travelF_mm / travelR_mm, info.iterations, info.residual_N
ap = veh.aero;
if nargin < 3 || isempty(ax), ax = 0; end
V = V .* ones(size(V)); ax = ax .* ones(size(V));
hF0 = getfield_or(ap, 'rideHeightFront_mm', 35); hR0 = getfield_or(ap, 'rideHeightRear_mm', 45);
hasMap = isfield(ap, 'map') && isstruct(ap.map) && getfield_or(ap.map, 'enabled', true) && isfield(veh, 'kin') && isfield(veh.kin, 'wheelRateF_Npmm');
[Fdown, Fdrag] = aero_forces(V, ap, ax);
cop = ap.CoP_front_frac * ones(size(V));
h = [hF0 * ones(size(V(:))), hR0 * ones(size(V(:)))];
info = struct('travelF_mm', zeros(size(V)), 'travelR_mm', zeros(size(V)), 'iterations', 0, 'residual_N', 0);
if ~hasMap
    % the wing angle still applies without a map
    [ClA, CdA, cop1] = aeroMap(ap, hF0, hR0);
    q = 0.5 * ap.rho_air .* V.^2;
    Fdown = q .* ClA .* pitchFactor(ap, ax, 'CL'); Fdrag = q .* CdA .* pitchFactor(ap, ax, 'CD'); cop = cop1 .* ones(size(V));
    return
end
% 16 Nov 2026 (aero interface F4): the ride height at an axle drops by the suspension travel AND the tyre's radial
% deflection under the same axle load (springs in series): drop = travel * (1 + wheelRate / tyreRate). The camber model
% keeps the suspension travel alone (info.travel*). veh.kin.tyreRate_Npmm absent = rigid tyre (the old behaviour).
kt = getfield_or(veh.kin, 'tyreRate_Npmm', Inf);
sF = 1 + veh.kin.wheelRateF_Npmm / kt; sR = 1 + veh.kin.wheelRateR_Npmm / kt;
for it = 1:4
    [tF, tR] = heave_travel(veh, ax, Fdown, cop);
    hF = hF0 - sF * tF; hR = hR0 - sR * tR;
    [ClA, CdA, copN] = aeroMap(ap, hF, hR);
    q = 0.5 * ap.rho_air .* V.^2;
    FdownN = q .* ClA .* pitchFactor(ap, ax, 'CL');
    info.residual_N = max(abs(FdownN(:) - Fdown(:)));
    Fdown = FdownN; Fdrag = q .* CdA .* pitchFactor(ap, ax, 'CD'); cop = copN;
    info.iterations = it;
end
% report the travel and the ride heights that go with the RETURNED force
% and centre of pressure (the loop's last travel came from the previous
% iterate; the difference is the residual, but the caller's camber model
% must see exactly the same travel for the same force)
[tF, tR] = heave_travel(veh, ax, Fdown, cop);
info.travelF_mm = tF; info.travelR_mm = tR;
h = [hF0 - sF * tF(:), hR0 - sR * tR(:)];
end

function f = pitchFactor(ap, ax, which)
g = 9.81; f = ones(size(ax));
if aeroHasRealMap(ap), return, end      % 16 Nov 2026 (P1.3): a real map carries pitch through hF / hR
fld = ['pitch_sensitivity_' which '_per_g'];
if isfield(ap, fld) && ap.(fld) ~= 0, f = max(1 + ap.(fld) .* ax ./ g, 0); end
end
