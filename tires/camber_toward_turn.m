function [cFL, cFR, cRL, cRR] = camber_toward_turn(veh, ay)
%CAMBER_TOWARD_TURN Each tyre's camber angle leaning TOWARD the turn centre
% [deg] (positive = beneficial camber thrust), at lateral acceleration ay.
%
%   [cFL, cFR, cRL, cRR] = camber_toward_turn(veh, ay)
%   ay : signed lateral acceleration [m/s^2] (any size), same convention as
%        four_corner_loads.m: ay > 0 puts the RIGHT wheels on the outside
%
% Camber to the GROUND (SAE per-wheel sign, negative = top inboard) is the
% static camber plus the body-roll effect: the body rolls by
%   phi = veh.roll_gradient_deg_per_g * |ay|/g
% and each wheel's camber to ground changes by +a*phi on the OUTSIDE wheel
% and -a*phi on the INSIDE wheel, a = veh.roll_camber_coeff_front/_rear
% (1 = wheel rigid to the body, 0 = perfect kinematic compensation;
% FSAE_Suspension_Sim's runRollSweep reports it from the hardpoints). A
% tyre makes camber thrust toward the side its top leans to, so
%   outside wheel: toward-turn camber = -(static + a*phi)   (negative static helps)
%   inside wheel:  toward-turn camber = +(static - a*phi)   (negative static hurts)
% Added 2026-09-24 (independent review R3-L8): the tyre model used to give
% every wheel a boost for |static camber|, i.e. credited the inside wheel
% too and ignored roll, which tilts both wheels out of the turn.
g = 9.81;
phi  = getfield_or(veh, 'roll_gradient_deg_per_g', 0) * abs(ay) / g;
if isfield(veh, 'kin') && veh.kin.useRollCurves
    % Phase 2 (28 Sep 2026): camber to the ground of the outer / inner wheel
    % straight from the paired roll-sweep kinematics of THIS car's hardpoints
    % (car/carDerive.m rollCurves), instead of static + coeff*roll. Beyond the
    % swept roll range the curve is extrapolated linearly.
    k = veh.kin;
    phiF = phi * getfield_or(k, 'rollFactorFront', 1); phiR = phi * getfield_or(k, 'rollFactorRear', 1);   % the frame twist (24 Oct 2026)
    camOF = interp1(k.rollF, k.camberOuterF, phiF, 'linear', 'extrap');  camIF = interp1(k.rollF, k.camberInnerF, phiF, 'linear', 'extrap');
    camOR = interp1(k.rollR, k.camberOuterR, phiR, 'linear', 'extrap');  camIR = interp1(k.rollR, k.camberInnerR, phiR, 'linear', 'extrap');
    outF = -camOF;  inF = camIF;     % toward-turn camber: negative SAE camber on the outer wheel helps,
    outR = -camOR;  inR = camIR;     % negative SAE camber on the inner wheel leans it AWAY from the turn
    rightOuter = ay >= 0;
    cFR = inF;  cFR(rightOuter) = outF(rightOuter);   cFL = outF;  cFL(rightOuter) = inF(rightOuter);
    cRR = inR;  cRR(rightOuter) = outR(rightOuter);   cRL = outR;  cRL(rightOuter) = inR(rightOuter);
    return
end
aF   = getfield_or(veh, 'roll_camber_coeff_front', 1);
aR   = getfield_or(veh, 'roll_camber_coeff_rear', 1);
gF   = veh.static_camber_front_deg;
gR   = veh.static_camber_rear_deg;
outF = -(gF + aF * phi);   inF = gF - aF * phi;
outR = -(gR + aR * phi);   inR = gR - aR * phi;
rightOuter = ay >= 0;                        % four_corner_loads.m: s = sign(ay), 0 -> +1
cFR = inF;  cFR(rightOuter) = outF(rightOuter);   cFL = outF;  cFL(rightOuter) = inF(rightOuter);
cRR = inR;  cRR(rightOuter) = outR(rightOuter);   cRL = outR;  cRL(rightOuter) = inR(rightOuter);
end
