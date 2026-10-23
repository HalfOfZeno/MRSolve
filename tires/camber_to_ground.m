function [cFL, cFR, cRL, cRR, info] = camber_to_ground(veh, ay, ax, Fdown)
%CAMBER_TO_GROUND Each tyre's camber leaning TOWARD the turn centre [deg]
% (positive = useful camber thrust) at lateral acceleration ay, longitudinal
% acceleration ax and total downforce Fdown - what the quasi-steady-state
% solver could not see before 8 Oct 2026: on top of static camber and body
% roll (tires/camber_toward_turn.m, the roll curves of this car's
% hardpoints) it adds
%   * aero heave: the downforce compresses both corners of an axle by
%     Fdown_axle / 2 / wheelRate and the travel curve gives the camber,
%   * braking / traction pitch: the longitudinal load transfer's SPRING
%     share ((1 - anti-dive) under braking at the front, (1 - anti-lift) at
%     the rear; (1 - anti-squat) at the driven rear under traction) deflects
%     the corners the same way,
%   * compliance: hp.compliance.camberPerFy per N of outboard lateral force
%     (the outside wheel's force is inboard), same convention as the
%     transient model.
% The heave-camber limit of the geometry targets (design.maxHeaveCamber_deg)
% was the guard for these effects while they were invisible; they are now
% scored where they act. With ax = 0, Fdown = 0 and zero compliance this
% reduces exactly to camber_toward_turn.
%
%   [cFL, cFR, cRL, cRR] = camber_to_ground(veh, ay, ax, Fdown)
%     ay, ax : m/s^2 (any size, same convention as four_corner_loads: ay > 0
%              puts the RIGHT wheels outside; ax > 0 = traction)
%     Fdown  : total aero downforce [N] (scalar or the size of ay)
%   info.travelF_mm / travelR_mm : the heave + pitch travel per corner
%   info.dCamberHeaveF / R [deg] : the SAE camber change from that travel
[cFL, cFR, cRL, cRR] = camber_toward_turn(veh, ay);
info = struct('travelF_mm', zeros(size(ay)), 'travelR_mm', zeros(size(ay)), 'dCamberHeaveF', zeros(size(ay)), 'dCamberHeaveR', zeros(size(ay)));
if ~isfield(veh, 'kin') || ~isfield(veh.kin, 'travel') || ~isfield(veh.kin, 'wheelRateF_Npmm'), return, end
k = veh.kin;
if nargin < 3 || isempty(ax), ax = zeros(size(ay)); end
if nargin < 4 || isempty(Fdown), Fdown = zeros(size(ay)); end
ax = ax .* ones(size(ay)); Fdown = Fdown .* ones(size(ay));
m = veh.mass_total;
% ---- travel per corner: aero heave + pitch (spring share of the transfer) ----
% one formula with the ride-height model (tires/heave_travel.m, 14 Oct 2026)
[travelF, travelR] = heave_travel(veh, ax, Fdown);
dCamF = camberAt(k.travel.front, travelF) - camberAt(k.travel.front, 0);
dCamR = camberAt(k.travel.rear, travelR) - camberAt(k.travel.rear, 0);
% ---- compliance camber from the lateral force each wheel carries ----
compF = getfield_or(k, 'compCamberPerFyF', 0); compR = getfield_or(k, 'compCamberPerFyR', 0);
w = veh.weight_dist_front;
FyF = m .* abs(ay) * w / 2; FyR = m .* abs(ay) * (1 - w) / 2;    % per wheel, the axle share split evenly
dCompOutF = compF * (-FyF); dCompInF = compF * FyF;              % outside wheel: inboard force
dCompOutR = compR * (-FyR); dCompInR = compR * FyR;
% ---- SAE per-wheel camber change -> toward-turn change: outer wheel -d, inner wheel +d
rightOuter = ay >= 0;
dOutF = dCamF + dCompOutF; dInF = dCamF + dCompInF;
dOutR = dCamR + dCompOutR; dInR = dCamR + dCompInR;
cFR = cFR + (-dOutF) .* rightOuter + dInF .* ~rightOuter;
cFL = cFL + dInF .* rightOuter + (-dOutF) .* ~rightOuter;
cRR = cRR + (-dOutR) .* rightOuter + dInR .* ~rightOuter;
cRL = cRL + dInR .* rightOuter + (-dOutR) .* ~rightOuter;
info.travelF_mm = travelF; info.travelR_mm = travelR; info.dCamberHeaveF = dCamF; info.dCamberHeaveR = dCamR;
end

function c = camberAt(curve, travel)
ok = isfinite(curve.travel_mm) & isfinite(curve.camber_deg);
if nnz(ok) < 2, c = zeros(size(travel)); return, end
c = interp1(curve.travel_mm(ok), curve.camber_deg(ok), travel, 'linear', 'extrap');
end
