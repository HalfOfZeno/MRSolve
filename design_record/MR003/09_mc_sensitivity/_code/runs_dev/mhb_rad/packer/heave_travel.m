function [travelF, travelR] = heave_travel(veh, ax, Fdown, cop)
%HEAVE_TRAVEL SHADOW COPY (runs/_dev/mhb/rad/packer, 21 Nov 2026) of tires/heave_travel.m + an optional PACKER (bump rubber) per axle.
% Identical to the tracked file unless getappdata(0, 'MR_PACKER') is a struct with fields front / rear (wheel travel in mm where the packer
% touches; Inf = none) and mult (wheel-rate multiplier once on the packer). Then, per axle, travel = min(lin, s) + max(lin - s, 0) / mult,
% lin = the linear travel of the tracked formula (the rh1.m clearance model, packer at s_max then mult x rate).
% Limitation: aero_converged adds the tyre deflection as travel * wheelRate / tyreRate, so beyond the packer the tyre share is under-counted.
if nargin < 4 || isempty(cop), cop = veh.aero.CoP_front_frac; end
k = veh.kin;
ax = ax .* ones(size(Fdown)); cop = cop .* ones(size(Fdown));
m = veh.mass_total;
FdF = Fdown .* cop; FdR = Fdown - FdF;
dFz = m .* ax .* veh.cg_height ./ veh.wheelbase;
brk = ax < 0;
springF = -dFz .* (1 - k.antiDiveFront .* brk);
springR =  dFz .* (1 - k.antiSquatRear .* ~brk - k.antiLiftRear .* brk);
travelF = (FdF + springF) / 2 ./ max(k.wheelRateF_Npmm, 1e-3);
travelR = (FdR + springR) / 2 ./ max(k.wheelRateR_Npmm, 1e-3);
pk = getappdata(0, 'MR_PACKER');
if isstruct(pk)
    if isfinite(pk.front), travelF = min(travelF, pk.front) + max(travelF - pk.front, 0) / pk.mult; end
    if isfinite(pk.rear), travelR = min(travelR, pk.rear) + max(travelR - pk.rear, 0) / pk.mult; end
end
end
