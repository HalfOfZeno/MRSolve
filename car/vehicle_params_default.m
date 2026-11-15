function p = vehicle_params_default(car)
%VEHICLE_PARAMS_DEFAULT Legacy top-level vehicle-parameter view for the
% lap-sim code (build_vehicle.m and friends).
%   p = vehicle_params_default()      the suite's default car (carDefault.m)
%   p = vehicle_params_default(car)   a given car struct
%
% Since the FSAE_Suspension_Sim + FSAE_LTS merge (28 Sep 2026) this file holds NO numbers:
% everything comes from car/carDefault.m through car/carVehicleParams.m,
% and the suspension-derived fields (LLTD_front, roll-centre heights, roll
% gradient, roll-camber coefficients) are solved from the car's own
% hardpoints by car/carDerive.m instead of being typed in. The original
% FSAE_LTS file is kept at archive/misc/vehicle_params_default_LTS_original.m.
if nargin < 1 || isempty(car), car = carDefault(); end
p = carVehicleParams(car);
end
