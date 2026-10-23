function [travelF, travelR] = heave_travel(veh, ax, Fdown, cop)
%HEAVE_TRAVEL The wheel travel (mm, + bump) of each axle's corners under
% the aero downforce and the longitudinal load transfer's spring share -
% the one formula behind tires/camber_to_ground.m (camber) and
% aero/aero_converged.m (ride height), so both see the same car.
%   travelF = (Fdown * cop + springF) / 2 / wheelRateF
%   springF = -dFz * (1 - antiDive * braking)        dFz = m ax h / L
%   springR =  dFz * (1 - antiSquat * traction - antiLift * braking)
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
end
