function vp = vehicleParams(car)
%VEHICLEPARAMS Legacy vehicle-parameter view for the kinematics code.
%   vp = vehicleParams()      parameters of the suite's default car (carDefault.m)
%   vp = vehicleParams(car)   parameters of a given car struct
%
% Since the FSAE_Suspension_Sim + FSAE_LTS merge (28 Sep 2026) this file holds NO numbers:
% every value comes from car/carDefault.m through car/carToVp.m, so the
% kinematics and the lap simulator can never disagree about the car again.
% The original FSAE_Suspension_Sim file, with its full derivation
% comments, is kept at archive/misc/vehicleParams_SuspSim_original.m and
% summarised in docs/kinematics_ASSUMPTIONS.md.
if nargin < 1 || isempty(car), car = carDefault(); end
vp = carToVp(car);
end
